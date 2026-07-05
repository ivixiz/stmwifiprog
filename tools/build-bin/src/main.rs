use std::{
    env,
    path::{Path, PathBuf},
    process::{Command, ExitCode},
};

const TARGET: &str = "thumbv7em-none-eabihf";
const BINARY_NAME: &str = "stm32g474";
const OBJCOPY: &str =
    "/home/dima/st/stm32cubeclt_1.19.0/GNU-tools-for-STM32/bin/arm-none-eabi-objcopy";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let project_dir = project_dir()?;

    let status = Command::new(cargo())
        .arg("build")
        .arg("--release")
        .current_dir(&project_dir)
        .status()
        .map_err(|error| format!("failed to run cargo build: {error}"))?;

    if !status.success() {
        return Err(format!("cargo build failed with status {status}"));
    }

    let release_dir = project_dir.join("target").join(TARGET).join("release");
    let elf = release_dir.join(BINARY_NAME);
    let bin = release_dir.join(format!("{BINARY_NAME}.bin"));

    let status = Command::new(OBJCOPY)
        .arg("-O")
        .arg("binary")
        .arg(&elf)
        .arg(&bin)
        .status()
        .map_err(|error| format!("failed to run objcopy: {error}"))?;

    if !status.success() {
        return Err(format!("objcopy failed with status {status}"));
    }

    println!("updated {}", bin.display());
    Ok(())
}

fn project_dir() -> Result<PathBuf, String> {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .ok_or_else(|| "failed to resolve stmencoled project directory".to_string())
}

fn cargo() -> String {
    env::var("CARGO").unwrap_or_else(|_| "cargo".to_string())
}
