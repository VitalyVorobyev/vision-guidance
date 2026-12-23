//! `vg-cli cell`: check a cell file and say whether the simulator can run it.

use std::path::PathBuf;
use std::process::ExitCode;

use clap::Args;
use vg_eval::{camera_mount_notes, describe_tool};
use vg_sim::{Cell, CellDeviations, SimError, Workcell};

/// Most problems that are printed.
const SHOWN: usize = 10;

#[derive(Args, Debug)]
pub struct CellArgs {
    /// The cell file (`vg-cell/1`). The robot it names is read as well.
    pub file: PathBuf,
}

/// Exit code 0: valid, and the simulator can run it. 1: not valid. 2: valid, but the simulator
/// cannot run it yet.
pub fn run(args: &CellArgs) -> ExitCode {
    let cell = match Cell::load(&args.file) {
        Ok(cell) => cell,
        Err(error) => {
            println!("not valid: {}", args.file.display());
            print_problems(&error);
            return ExitCode::from(1);
        }
    };
    println!("valid: {}", args.file.display());
    match Workcell::from_cell(&cell, &CellDeviations::default()) {
        Ok(_) => {
            println!("the simulator can run this cell");
            for line in describe_tool(&cell) {
                println!("{line}");
            }
            for note in camera_mount_notes(&cell) {
                println!("note: {note}");
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            println!("the simulator cannot run this cell yet:");
            print_problems(&error);
            ExitCode::from(2)
        }
    }
}

fn print_problems(error: &SimError) {
    let (SimError::Cell { error, .. } | SimError::UnsupportedCell(error)) = error else {
        println!("  {error}");
        return;
    };
    for issue in error.issues.iter().take(SHOWN) {
        println!("  {issue}");
    }
    if let Some(more @ 1..) = error.issues.len().checked_sub(SHOWN) {
        println!("  and {more} more");
    }
}
