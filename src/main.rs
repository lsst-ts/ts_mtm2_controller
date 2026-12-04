// This file is part of ts_mtm2_controller.
//
// Developed for the Vera Rubin Observatory Systems.
// This product includes software developed by the LSST Project
// (https://www.lsst.org).
// See the COPYRIGHT file at the top-level directory of this distribution
// for details of code ownership.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

use clap::Parser;
use flexi_logger::{
    Age, Cleanup, Criterion, DeferredNow, Duplicate, FileSpec, Logger, LoggerHandle, Naming,
    WriteMode,
};
use log::{error, info, logger, Record};
use std::io::Write;
use std::panic::set_hook;
use std::path::Path;
use std::thread::sleep;
use std::time::Duration;

use run_m2::application;
use ts_control_utils::utility::get_parameter;

#[cfg(feature = "realtime")]
use libc::{mlockall, MCL_CURRENT, MCL_FUTURE};

#[cfg(feature = "realtime")]
use std::io::Error;

#[cfg(feature = "realtime")]
use log::error;

#[derive(Parser, Debug)]
#[command(name = "control system", about = "M2 mirror control system.")]
struct Cli {
    /// GUI command port to override the configuration file (0 = no override).
    #[arg(long, default_value_t = 0)]
    gui_command_port: i32,

    /// GUI telemetry port to override the configuration file (0 = no override).
    #[arg(long, default_value_t = 0)]
    gui_telemetry_port: i32,

    /// CSC command port to override the configuration file (0 = no override).
    #[arg(long, default_value_t = 0)]
    csc_command_port: i32,

    /// CSC telemetry port to override the configuration file (0 = no override).
    #[arg(long, default_value_t = 0)]
    csc_telemetry_port: i32,

    /// Run the simulation mode.
    #[arg(short, long)]
    simulate: bool,
}

fn main() {
    // Parse the command line arguments
    let cli = Cli::parse();

    // Initiate the logger
    let config_file = Path::new("config/parameters_app.yaml");
    let logger_handle = initiate_logger(
        get_parameter(config_file, "log_directory"),
        get_parameter(config_file, "log_basename"),
        get_parameter(config_file, "log_suffix"),
        get_parameter(config_file, "log_size"),
        get_parameter(config_file, "log_file_keep_days"),
    );

    if let Ok(level_filter) = logger_handle.current_max_level() {
        info!("Log level: {}.", level_filter);
    }

    // Capture panics and log them before exiting
    set_hook(Box::new(|panic_info| {
        error!("Application panicked: {}", panic_info);

        logger().flush();

        // Sleep some time for the background logging thread to drain
        sleep(Duration::from_millis(100));
    }));

    // Lock memory to prevent latency spikes from paging
    #[cfg(feature = "realtime")]
    {
        unsafe {
            if mlockall(MCL_CURRENT | MCL_FUTURE) != 0 {
                panic!("Failed to lock the memory: {}.", Error::last_os_error());
            }
        }
    }

    // Run the application
    application::run(
        cli.gui_command_port,
        cli.gui_telemetry_port,
        cli.csc_command_port,
        cli.csc_telemetry_port,
        cli.simulate,
        Some(logger_handle),
    );
}

/// Initiate the logger.
///
/// # Arguments
/// * `directory` - Log file directory.
/// * `basename` - Log file basename.
/// * `suffix` - Log file suffix.
/// * `size` - Log file size to rotate in bytes.
/// * `keep_days` - Log file keep days.
fn initiate_logger(
    directory: String,
    basename: String,
    suffix: String,
    size: u64,
    keep_days: usize,
) -> LoggerHandle {
    let file_spec = FileSpec::default()
        .directory(directory)
        .basename(basename)
        .suffix(suffix);

    match Logger::try_with_str("info").and_then(|logger| {
        logger
            .format(log_format)
            .log_to_file(file_spec)
            .duplicate_to_stdout(Duplicate::All)
            .rotate(
                Criterion::AgeOrSize(Age::Day, size),
                Naming::TimestampsDirect,
                Cleanup::KeepForDays(keep_days),
            )
            .write_mode(WriteMode::Async)
            .start_with_specfile(Path::new("config/logspecification.toml"))
    }) {
        Ok(logger_handle) => logger_handle,
        Err(error) => panic!("Failed to initialize logger: {error}."),
    }
}

/// Log format for the logger.
///
/// # Arguments
/// * `writer` - Log writer.
/// * `now` - Current time.
/// * `record` - Log record.
///
/// # Returns
/// Result of the log format operation.
fn log_format(
    writer: &mut dyn Write,
    now: &mut DeferredNow,
    record: &Record,
) -> std::io::Result<()> {
    write!(
        writer,
        "{} [{}] ({}) {}",
        now.format("%Y/%m/%d %H:%M:%S%.3f"),
        record.level(),
        record.target(),
        record.args(),
    )
}
