//! School mod: the data contract between the client and this library.
//!
//! Matches the mods repository's published file shape (see its README for the policy fold). A
//! mod is the JSON document a client fetches and hands over whole; the library never touches
//! the network.

use serde::{Deserialize, Serialize};

/// One gender's distance band, expanded from the mod's folded `policy` object.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RunRules {
    /// `distanceBandBySex[sex][1]`: the daily cap in metres.
    pub day_goal_m: f64,
    /// `distanceBandBySex[sex][0]`: the shortest scored run.
    pub min_distance_m: f64,
}

impl RunRules {
    /// One per-sex band out of the folded policy object: `[minDistance, dayGoal]`.
    fn from_band(band: &serde_json::Value) -> Result<Self, String> {
        let pair = band
            .as_array()
            .filter(|a| a.len() == 2)
            .ok_or_else(|| "policy distanceBandBySex band must be [minDistance, dayGoal]".to_string())?;
        let min_distance = pair[0]
            .as_f64()
            .ok_or_else(|| "policy distanceBandBySex minDistance is not a number".to_string())?;
        let day_goal = pair[1]
            .as_f64()
            .ok_or_else(|| "policy distanceBandBySex dayGoal is not a number".to_string())?;
        if day_goal <= 0.0 || min_distance < 0.0 {
            return Err("policy distanceBandBySex out of range".to_string());
        }
        Ok(Self {
            day_goal_m: day_goal,
            min_distance_m: min_distance,
        })
    }
}

/// A parsed school mod: name, both sexes' distance bands, fence, road features.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SchoolMod {
    pub school: String,
    /// Indexed by the server's `sex` value: slot 0 is sex 0 (female), slot 1 is sex 1 (male).
    pub policy: [RunRules; 2],
    /// Fence points in the mod's own [lat, lng] order.
    pub fence_ll: Vec<(f64, f64)>,
    /// GeoJSON features (GCJ-02 lng/lat), handed to CampusMap as-is.
    pub roads_features: Vec<serde_json::Value>,
    /// updatedAt / authors, untouched.
    pub meta: serde_json::Value,
}

impl SchoolMod {
    /// Validate and wrap one mod JSON document (fast-fail on shape).
    pub fn from_value(data: &serde_json::Value) -> Result<Self, String> {
        let obj = data
            .as_object()
            .ok_or_else(|| "mod must be a JSON object".to_string())?;
        let school = obj
            .get("meta")
            .and_then(|meta| meta.get("school"))
            .and_then(|s| s.as_str())
            .map(|s| s.trim().to_string())
            .unwrap_or_default();
        if school.is_empty() {
            return Err("mod has no meta.school name".to_string());
        }
        // The mod's policy is the folded consumer-shaped object the mods repository publishes;
        // the only per-sex data is `distanceBandBySex`.
        let policy = obj
            .get("policy")
            .and_then(|p| p.as_object())
            .ok_or_else(|| "mod policy must be the folded policy object".to_string())?;
        let bands = policy
            .get("distanceBandBySex")
            .and_then(|v| v.as_array())
            .filter(|a| a.len() == 2)
            .ok_or_else(|| "policy distanceBandBySex must be two bands indexed by sex".to_string())?;
        let female = RunRules::from_band(&bands[0])?;
        let male = RunRules::from_band(&bands[1])?;
        let fence = obj.get("fence").ok_or_else(|| "mod has no fence".to_string())?;
        let points = fence
            .get("points")
            .and_then(|p| p.as_array())
            .ok_or_else(|| "fence has no points".to_string())?;
        let mut fence_ll = Vec::with_capacity(points.len());
        for p in points {
            let arr = p
                .as_array()
                .filter(|a| a.len() >= 2)
                .ok_or_else(|| "fence points malformed".to_string())?;
            let lat = arr[0]
                .as_f64()
                .ok_or_else(|| "fence points malformed".to_string())?;
            let lng = arr[1]
                .as_f64()
                .ok_or_else(|| "fence points malformed".to_string())?;
            fence_ll.push((lat, lng));
        }
        if fence_ll.len() < 3 {
            return Err("fence has fewer than 3 points".to_string());
        }
        let roads = obj.get("roads").ok_or_else(|| "mod has no roads".to_string())?;
        let roads_features = roads
            .get("features")
            .and_then(|f| f.as_array())
            .cloned()
            .ok_or_else(|| "roads carries no features".to_string())?;
        if roads_features.is_empty() {
            return Err("roads carries no features".to_string());
        }
        Ok(Self {
            school,
            policy: [female, male],
            fence_ll,
            roads_features,
            meta: obj.get("meta").cloned().unwrap_or(serde_json::Value::Null),
        })
    }

    /// Load one collected mod JSON from disk (the client fetched it).
    pub fn from_path(path: impl AsRef<std::path::Path>) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let data: serde_json::Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        Self::from_value(&data)
    }

    /// The sex's policy slot, indexed by the server's `sex` value (0 female, 1 male).
    pub fn rules_for(&self, sex: usize) -> Result<&RunRules, String> {
        self.policy
            .get(sex)
            .ok_or_else(|| format!("unknown sex: {sex}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn valid_mod() -> serde_json::Value {
        json!({
            "meta": {"school": "Test School", "updatedAt": "2026-12-04"},
            "policy": {
                "paceBand": [2.17, 10.0],
                "cadenceBand": [60, 300],
                "distanceBandBySex": [[1000, 5000.0], [1500, 8000.0]]
            },
            "fence": {"points": [[22.4, 113.4], [22.5, 113.4], [22.5, 113.5]]},
            "roads": {"features": [
                {"type": "Feature", "properties": {"desc": "road"},
                 "geometry": {"type": "LineString",
                              "coordinates": [[113.40, 22.40], [113.41, 22.41]]}}
            ]}
        })
    }

    #[test]
    fn wraps_all_sections_and_expands_the_distance_bands() {
        let m = SchoolMod::from_value(&valid_mod()).unwrap();
        assert_eq!(m.school, "Test School");
        assert_eq!(m.policy[1].day_goal_m, 8000.0);
        assert_eq!(m.policy[0].min_distance_m, 1000.0);
        assert_eq!(m.fence_ll.len(), 3);
        assert_eq!(m.roads_features.len(), 1);
    }

    #[test]
    fn sex_lookup_and_fail_fast() {
        let m = SchoolMod::from_value(&valid_mod()).unwrap();
        assert!(m.rules_for(1).is_ok());
        assert!(m.rules_for(0).is_ok());
        assert!(m.rules_for(2).is_err());
        let mut broken = valid_mod();
        broken["meta"]["school"] = json!("");
        assert!(SchoolMod::from_value(&broken).is_err());
        // The old two-slot array shape is the pre-fold shape: refused, not misread.
        let mut array_shape = valid_mod();
        array_shape["policy"] = json!([{"dayGoal": 5000.0, "minDistance": 1000.0},
                                       {"dayGoal": 8000.0, "minDistance": 1500.0}]);
        assert!(SchoolMod::from_value(&array_shape).is_err());
        let mut one_band = valid_mod();
        one_band["policy"]["distanceBandBySex"] =
            json!([[1000, 5000.0]]);
        assert!(SchoolMod::from_value(&one_band).is_err());
        let mut no_band = valid_mod();
        no_band["policy"].as_object_mut().unwrap().remove("distanceBandBySex");
        assert!(SchoolMod::from_value(&no_band).is_err());
        let mut bad_fence = valid_mod();
        bad_fence["fence"]["points"] = json!([[22.4, 113.4]]);
        assert!(SchoolMod::from_value(&bad_fence).is_err());
    }
}
