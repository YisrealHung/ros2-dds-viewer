//! egui's bundled fonts have no CJK glyphs; add a system font as fallback.

use egui::{FontData, FontDefinitions, FontFamily};
use std::sync::Arc;

const CANDIDATES: &[&str] = &[
    "C:/Windows/Fonts/msjh.ttc", // Microsoft JhengHei (Traditional Chinese)
    "C:/Windows/Fonts/msyh.ttc", // Microsoft YaHei
    "C:/Windows/Fonts/mingliu.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/System/Library/Fonts/PingFang.ttc",
];

/// Returns whether a Chinese font was found.
pub fn install(ctx: &egui::Context) -> bool {
    let mut fonts = FontDefinitions::default();
    let found = CANDIDATES.iter().find_map(|p| std::fs::read(p).ok());
    let has_cjk = found.is_some();
    if let Some(bytes) = found {
        fonts
            .font_data
            .insert("cjk".into(), Arc::new(FontData::from_owned(bytes)));
        for family in [FontFamily::Proportional, FontFamily::Monospace] {
            fonts.families.entry(family).or_default().push("cjk".into());
        }
    } else {
        log::warn!("no CJK font found; Chinese text will not render");
    }
    ctx.set_fonts(fonts);
    has_cjk
}
