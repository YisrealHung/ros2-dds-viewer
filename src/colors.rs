//! Occupancy grid → RGBA conversion (same palette as the Python viewer).

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MapLayer {
    Static,
    GlobalCostmap,
    LocalCostmap,
}

/// Unmultiplied RGBA for one occupancy cell.
pub fn cell_rgba(layer: MapLayer, v: i8) -> [u8; 4] {
    match layer {
        MapLayer::Static => match v {
            v if v < 0 => [30, 35, 48, 130],    // unknown
            0 => [55, 65, 85, 170],             // free
            v if v >= 50 => [0, 220, 255, 240], // wall
            _ => [0, 160, 220, 180],            // low cost
        },
        MapLayer::GlobalCostmap | MapLayer::LocalCostmap => {
            let local = layer == MapLayer::LocalCostmap;
            if v >= 100 {
                [235, 80, 85, if local { 140 } else { 115 }]
            } else if v > 0 {
                let c = v as f32 / 99.0;
                let a = if local {
                    (25.0 + c * 85.0).min(110.0)
                } else {
                    (15.0 + c * 70.0).min(85.0)
                };
                [
                    (30.0 + c * 200.0).clamp(0.0, 255.0) as u8,
                    (180.0 - c * 100.0).clamp(0.0, 255.0) as u8,
                    (220.0 - c * 110.0).clamp(0.0, 255.0) as u8,
                    a as u8,
                ]
            } else {
                [0, 0, 0, 0] // free / unknown: transparent
            }
        }
    }
}

pub fn grid_to_rgba(layer: MapLayer, data: &[i8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() * 4);
    for &v in data {
        out.extend_from_slice(&cell_rgba(layer, v));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_palette() {
        assert_eq!(cell_rgba(MapLayer::Static, -1)[3], 130);
        assert_eq!(cell_rgba(MapLayer::Static, 0), [55, 65, 85, 170]);
        assert_eq!(cell_rgba(MapLayer::Static, 100), [0, 220, 255, 240]);
    }

    #[test]
    fn global_costmap_is_paler_than_local() {
        for v in [10i8, 50, 99, 100] {
            assert!(
                cell_rgba(MapLayer::GlobalCostmap, v)[3] < cell_rgba(MapLayer::LocalCostmap, v)[3]
            );
        }
        assert_eq!(cell_rgba(MapLayer::LocalCostmap, -1)[3], 0);
    }
}
