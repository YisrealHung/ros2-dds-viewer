//! Chinese / English UI text.
//!
//! The language is a process-wide setting so the DDS thread and the UI agree.
//! Messages that stay on screen (log lines, the status badge) are kept as
//! [`Text`] with both languages, so switching language re-renders them too.

use std::fmt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lang {
    Zh,
    En,
}

static ENGLISH: AtomicBool = AtomicBool::new(false);

pub fn lang() -> Lang {
    if is_en() { Lang::En } else { Lang::Zh }
}

pub fn is_en() -> bool {
    ENGLISH.load(Ordering::Relaxed)
}

pub fn set_lang(lang: Lang) {
    ENGLISH.store(lang == Lang::En, Ordering::Relaxed);
}

/// Text in both languages; shows the current one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Text {
    pub zh: String,
    pub en: String,
}

impl Text {
    /// The same string in both languages (paths, raw error text).
    pub fn same(s: impl Into<String>) -> Text {
        let s = s.into();
        Text {
            zh: s.clone(),
            en: s,
        }
    }

    pub fn get(&self) -> &str {
        if is_en() { &self.en } else { &self.zh }
    }
}

impl std::ops::Deref for Text {
    type Target = str;
    fn deref(&self) -> &str {
        self.get()
    }
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.get())
    }
}

/// Pick the Chinese or English value for the current language.
#[macro_export]
macro_rules! tr {
    ($zh:expr, $en:expr $(,)?) => {
        if $crate::i18n::is_en() { $en } else { $zh }
    };
}

/// Build a [`Text`]: `txt!("中文 {x}", "English {x}")`. Both strings are
/// `format!` strings and may capture variables or take the same arguments.
#[macro_export]
macro_rules! txt {
    ($zh:literal, $en:literal $(, $arg:expr)* $(,)?) => {
        $crate::i18n::Text {
            zh: format!($zh $(, $arg)*),
            en: format!($en $(, $arg)*),
        }
    };
}

/// Starting language: `ROS2_VIEWER_LANG` (zh/en), then the saved choice,
/// otherwise Chinese only when a Chinese font is available and Windows itself
/// is in Chinese.
pub fn initial(has_cjk_font: bool) -> Lang {
    match std::env::var("ROS2_VIEWER_LANG").as_deref() {
        Ok("en") => return Lang::En,
        Ok("zh") => return Lang::Zh,
        _ => {}
    }
    match load() {
        Some(l) if l == Lang::En || has_cjk_font => l,
        _ if has_cjk_font && system_is_chinese() => Lang::Zh,
        _ => Lang::En,
    }
}

#[cfg(windows)]
fn system_is_chinese() -> bool {
    unsafe extern "system" {
        fn GetUserDefaultUILanguage() -> u16;
    }
    // SAFETY: no arguments, returns a LANGID.
    let id = unsafe { GetUserDefaultUILanguage() };
    id & 0x3ff == 0x04 // LANG_CHINESE
}

#[cfg(not(windows))]
fn system_is_chinese() -> bool {
    std::env::var("LANG").is_ok_and(|l| l.starts_with("zh"))
}

fn settings_file() -> Option<PathBuf> {
    let base = std::env::var_os("APPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join("ros2-dds-viewer").join("language"))
}

fn load() -> Option<Lang> {
    match std::fs::read_to_string(settings_file()?).ok()?.trim() {
        "zh" => Some(Lang::Zh),
        "en" => Some(Lang::En),
        _ => None,
    }
}

/// Remember the choice for the next start (best effort).
pub fn save(lang: Lang) {
    let Some(path) = settings_file() else { return };
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let _ = std::fs::write(path, if lang == Lang::En { "en" } else { "zh" });
}

#[cfg(test)]
mod tests {
    #[test]
    fn txt_formats_both_languages() {
        let n = 3;
        let t = txt!("{n} 個點", "{n} points");
        assert_eq!(t.zh, "3 個點");
        assert_eq!(t.en, "3 points");
        let t = txt!("{:.1} 公尺", "{:.1} m", 2.0);
        assert_eq!((t.zh.as_str(), t.en.as_str()), ("2.0 公尺", "2.0 m"));
    }
}
