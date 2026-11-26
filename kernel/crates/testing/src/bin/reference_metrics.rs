//! Measures a STEP file: its bodies, faces, volume and area, as JSON.

use std::path::PathBuf;

fn main() {
    let mut args = std::env::args_os();
    let program = args.next().unwrap_or_default();
    let Some(path) = args.next().map(PathBuf::from) else {
        eprintln!("usage: {} STEP_FILE", PathBuf::from(program).display());
        std::process::exit(2);
    };
    if args.next().is_some() {
        eprintln!("usage: reference_metrics STEP_FILE");
        std::process::exit(2);
    }
    let result = std::fs::read(&path)
        .map_err(|error| format!("cannot read {}: {error}", path.display()))
        .and_then(|bytes| pm_testing::measure_reference(&bytes));
    match result {
        Ok(metrics) => match serde_json::to_string(&metrics) {
            Ok(json) => println!("{json}"),
            Err(error) => {
                eprintln!("cannot encode the result: {error}");
                std::process::exit(1);
            }
        },
        Err(reason) => {
            eprintln!("{reason}");
            std::process::exit(1);
        }
    }
}
