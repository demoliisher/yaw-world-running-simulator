//! Longitude/latitude <-> local metric plane (equirectangular approximation).
//!
//! Matches Python `geo/projection.py` exactly: at campus scale (~1 km) the
//! error is far below the tracing error of the roads themselves.

/// Longitude/latitude -> local metric coordinates around a centre.
#[derive(Debug, Clone)]
pub struct LocalProjection {
    pub lon0: f64,
    pub lat0: f64,
    mx: f64,
    my: f64,
}

impl LocalProjection {
    pub fn new(lon0: f64, lat0: f64) -> Self {
        let phi = lat0.to_radians();
        let mx = 111_412.84 * phi.cos() - 93.5 * (3.0 * phi).cos();
        let my = 111_132.92 - 559.82 * (2.0 * phi).cos() + 1.175 * (4.0 * phi).cos();
        Self { lon0, lat0, mx, my }
    }

    /// Metres east/north of the centre.
    pub fn xy(&self, lon: f64, lat: f64) -> (f64, f64) {
        ((lon - self.lon0) * self.mx, (lat - self.lat0) * self.my)
    }

    /// Inverse of [`xy`](Self::xy).
    pub fn lonlat(&self, x: f64, y: f64) -> (f64, f64) {
        (self.lon0 + x / self.mx, self.lat0 + y / self.my)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips() {
        let p = LocalProjection::new(113.414, 22.476);
        let (x, y) = p.xy(113.42, 22.48);
        let (lon, lat) = p.lonlat(x, y);
        assert!((lon - 113.42).abs() < 1e-9);
        assert!((lat - 22.48).abs() < 1e-9);
    }

    #[test]
    fn scales_match_the_python_reference() {
        let p = LocalProjection::new(113.414, 22.476);
        // 0.001 degree of longitude east ~ 102.7 m at this latitude.
        let (x, _) = p.xy(113.415, 22.476);
        assert!((x - 102.8).abs() < 1.0);
        // 0.001 degree of latitude north ~ 111.1 m everywhere.
        let (_, y) = p.xy(113.414, 22.477);
        assert!((y - 111.1).abs() < 1.0);
    }
}
