//! Windows Firewall helper.
//!
//! The Python version opened UDP 7400-7600 only, which covers domain 0 alone
//! (domain d uses ports from 7400 + 250·d), and asked for elevation on every
//! start. Here the rule allows inbound UDP for *this program* (any port, any
//! domain), is only checked at startup, and is added when the user clicks.

pub const RULE_NAME: &str = "ROS2 DDS Viewer (Rust)";

#[cfg(windows)]
mod imp {
    use super::RULE_NAME;
    use std::os::windows::process::CommandExt;
    use std::process::Command;

    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    pub fn rule_exists() -> bool {
        Command::new("netsh")
            .args(["advfirewall", "firewall", "show", "rule"])
            .arg(format!("name={RULE_NAME}"))
            .creation_flags(CREATE_NO_WINDOW)
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false)
    }

    /// Ask for elevation (UAC) and add the rule. Returns once the prompt is shown.
    pub fn add_rule() -> Result<(), String> {
        let exe = std::env::current_exe().map_err(|e| e.to_string())?;
        // PowerShell single-quoted strings escape ' as ''.
        let exe = exe.display().to_string().replace('\'', "''");
        let args = format!(
            "advfirewall firewall add rule name=\"{RULE_NAME}\" dir=in action=allow protocol=UDP program=\"{exe}\" enable=yes profile=any"
        )
        .replace('\'', "''");
        let script = format!(
            "Start-Process -FilePath netsh -Verb RunAs -WindowStyle Hidden -Wait -ArgumentList '{args}'"
        );
        let status = Command::new("powershell")
            .args(["-NoProfile", "-NonInteractive", "-Command", &script])
            .creation_flags(CREATE_NO_WINDOW)
            .status()
            .map_err(|e| e.to_string())?;
        if status.success() {
            Ok(())
        } else {
            Err(crate::tr!(
                "使用者取消或 netsh 執行失敗",
                "cancelled by the user, or netsh failed"
            )
            .into())
        }
    }
}

#[cfg(not(windows))]
mod imp {
    pub fn rule_exists() -> bool {
        true
    }
    pub fn add_rule() -> Result<(), String> {
        Ok(())
    }
}

pub use imp::{add_rule, rule_exists};
