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

use serde_json::Value;
use std::{
    collections::HashMap,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{sync_channel, Receiver, SyncSender},
        Arc,
    },
    thread::{spawn, JoinHandle},
};
use tempfile::NamedTempFile;

#[cfg(feature = "realtime")]
use libc::{pthread_self, pthread_setschedparam, sched_get_priority_max, sched_param, SCHED_FIFO};

use crate::command::{
    command_control_loop::{
        CommandApplyForces, CommandMoveActuators, CommandPositionMirror, CommandResetActuatorSteps,
        CommandResetForceOffsets, CommandSetClosedLoopControlMode,
    },
    command_controller::{
        CommandClearErrors, CommandEnableOpenLoopMaxLimit, CommandFault, CommandLoadConfiguration,
        CommandRunScript, CommandSaveMirrorPosition, CommandSetConfigurationFile,
        CommandSetControlParameters, CommandSetEnabledFaultsMask, CommandSetHardpointList,
        CommandSetMirrorHome, CommandSetTemperatureOffset, CommandSwitchCommandSource,
        CommandSwitchForceBalanceSystem,
    },
    command_data_acquisition::{
        CommandGetInnerLoopControlMode, CommandGetScanRate, CommandReadCalibrationData,
        CommandReportServerId, CommandReportServerStatus, CommandResetInnerLoopController,
        CommandSetInnerLoopControlMode, CommandSetOffsetAndSensitivity, CommandSetScanRate,
        CommandSwitchDigitalOutput,
    },
    command_power_system::{CommandPower, CommandResetBreakers},
    command_schema::{Command, CommandSchema},
};
use crate::constants::BOUND_SYNC_CHANNEL;
use crate::control::control_loop_process::ControlLoopProcess;
use crate::controller::Controller;
use crate::daq::data_acquisition_process::DataAcquisitionProcess;
use crate::enums::{
    ClosedLoopControlMode, CommandStatus, Commander, DigitalInput, DigitalOutput, ErrorCode,
    PowerType,
};
use crate::interface::command_telemetry_server::CommandTelemetryServer;
use crate::power::power_system_process::PowerSystemProcess;
use crate::telemetry::{
    event::Event, telemetry::Telemetry, telemetry_control_loop::TelemetryControlLoop,
    telemetry_default::TelemetryDefault, telemetry_file::TelemetryFile,
    telemetry_file_process::TelemetryFileProcess, telemetry_power::TelemetryPower,
};
use crate::utility::{
    acknowledge_command, get_message_name, get_message_sequence_id, is_command, is_event,
    is_telemetry,
};
use ts_control_utils::{enums::BitEnum, utility::get_parameter};

#[allow(clippy::type_complexity)]
pub struct Model {
    // Controller
    controller: Controller,
    // Controller's command schema
    controller_command_schema: CommandSchema,
    // Commands
    commands: HashMap<String, Vec<String>>,
    // Is the simulation mode or not.
    is_simulation_mode: bool,
    // The digit of the telemetry.
    telemetry_digit: i32,
    // Servers.
    host: String,
    ports: HashMap<String, i32>,
    // Receivers from the TCP/IP servers.
    receivers_from_tcp: HashMap<Commander, Option<Receiver<Value>>>,
    // Receiver of the telemetry to the model.
    receiver_to_model: Receiver<Telemetry>,
    // Senders of the messages to the TCP/IP command telemetry servers.
    // The value is a tuple of the command (0) and telemetry (1) senders.
    senders_to_tcp: HashMap<
        Commander,
        (
            Option<SyncSender<Vec<Value>>>,
            Option<SyncSender<Vec<Value>>>,
        ),
    >,
    // Sender of the telemetry to the telemetry file process.
    sender_to_telemetry_file_process: Option<SyncSender<TelemetryFile>>,
    // Sender of the telemetry to the model.
    sender_to_model: Option<SyncSender<Telemetry>>,
    // An Arc instance that holds the AtomicBool instance to stop the threads.
    pub stop: Arc<AtomicBool>,
    // Handles of the threads.
    handles: Vec<JoinHandle<()>>,
    // Flag to stop publishing telemetry. This is for the test purpose only. For
    // the OS such as MacOS, the TCP/IP connection will be closed when the pipe
    // is full, which will cause the test to fail. This flag is used to prevent
    // publishing telemetry in such cases.
    stop_publish_telemetry: bool,
}

impl Model {
    /// Create a new model.
    ///
    /// # Arguments
    /// * `is_simulation_mode` - Is the simulation mode or not.
    /// * `host` - Host.
    /// * `port_command_gui` - Command port for the GUI.
    /// * `port_telemetry_gui` - Telemetry port for the GUI.
    /// * `port_command_csc` - Command port for the CSC.
    /// * `port_telemetry_csc` - Telemetry port for the CSC.
    ///
    /// # Returns
    /// A new model.
    pub fn new(
        is_simulation_mode: bool,
        host: &str,
        port_command_gui: i32,
        port_telemetry_gui: i32,
        port_command_csc: i32,
        port_telemetry_csc: i32,
    ) -> Self {
        let config_file = Path::new("config/parameters_app.yaml");

        let lut: String = get_parameter(config_file, "lut");
        log::info!("The look-up table of the {lut} is loaded.");

        let (sender_to_model, receiver_to_model) = sync_channel(BOUND_SYNC_CHANNEL);

        Self {
            controller: Controller::new(Path::new(&format!("config/lut/{lut}"))),
            controller_command_schema: Self::create_controller_command_schema(),
            commands: Self::create_commands(),

            is_simulation_mode,
            telemetry_digit: get_parameter(config_file, "telemetry_digit"),

            host: host.to_string(),
            ports: HashMap::from([
                (String::from("gui_command"), port_command_gui),
                (String::from("gui_telemetry"), port_telemetry_gui),
                (String::from("csc_command"), port_command_csc),
                (String::from("csc_telemetry"), port_telemetry_csc),
            ]),

            receivers_from_tcp: HashMap::from([(Commander::GUI, None), (Commander::CSC, None)]),
            receiver_to_model,

            senders_to_tcp: HashMap::from([
                (Commander::GUI, (None, None)),
                (Commander::CSC, (None, None)),
            ]),

            sender_to_telemetry_file_process: None,

            sender_to_model: Some(sender_to_model),

            stop: Arc::new(AtomicBool::new(false)),

            handles: Vec::new(),

            stop_publish_telemetry: false,
        }
    }

    /// Create commands.
    ///
    /// # Returns
    /// Commands.
    fn create_commands() -> HashMap<String, Vec<String>> {
        // The commands here need to be in the
        // DataAcquisitionProcess.create_command_schema()
        let commands_data_acquisition = vec![
            CommandSwitchDigitalOutput.name().to_string(),
            CommandGetInnerLoopControlMode.name().to_string(),
            CommandSetInnerLoopControlMode.name().to_string(),
            CommandReportServerId.name().to_string(),
            CommandReportServerStatus.name().to_string(),
            CommandReadCalibrationData.name().to_string(),
            CommandResetInnerLoopController.name().to_string(),
            CommandGetScanRate.name().to_string(),
            CommandSetScanRate.name().to_string(),
            CommandSetOffsetAndSensitivity.name().to_string(),
        ];

        // The commands here need to be in the
        // PowerSystemProcess.create_command_schema()
        let commands_power = vec![
            CommandPower.name().to_string(),
            CommandResetBreakers.name().to_string(),
        ];

        // The commands here need to be in the
        // ControlLoopProcess.create_command_schema()
        let commands_control_loop = vec![
            CommandSetClosedLoopControlMode.name().to_string(),
            CommandApplyForces.name().to_string(),
            CommandResetForceOffsets.name().to_string(),
            CommandPositionMirror.name().to_string(),
            CommandResetActuatorSteps.name().to_string(),
            CommandMoveActuators.name().to_string(),
        ];

        let commands_controller = Self::create_controller_command_schema()
            .commands
            .iter()
            .map(|command| command.name().to_string())
            .collect();

        HashMap::from([
            (String::from("data_acquisition"), commands_data_acquisition),
            (String::from("power"), commands_power),
            (String::from("control_loop"), commands_control_loop),
            (String::from("controller"), commands_controller),
        ])
    }

    /// Create the controller's command schema.
    ///
    /// # Returns
    /// Command schema.
    fn create_controller_command_schema() -> CommandSchema {
        let mut command_schema = CommandSchema::new();
        command_schema.add_command(Box::new(CommandClearErrors));
        command_schema.add_command(Box::new(CommandSwitchForceBalanceSystem));
        command_schema.add_command(Box::new(CommandSetTemperatureOffset));
        command_schema.add_command(Box::new(CommandSwitchCommandSource));
        command_schema.add_command(Box::new(CommandEnableOpenLoopMaxLimit));
        command_schema.add_command(Box::new(CommandSaveMirrorPosition));
        command_schema.add_command(Box::new(CommandSetMirrorHome));
        command_schema.add_command(Box::new(CommandLoadConfiguration));
        command_schema.add_command(Box::new(CommandSetControlParameters));
        command_schema.add_command(Box::new(CommandSetEnabledFaultsMask));
        command_schema.add_command(Box::new(CommandSetConfigurationFile));
        command_schema.add_command(Box::new(CommandSetHardpointList));
        command_schema.add_command(Box::new(CommandRunScript));
        command_schema.add_command(Box::new(CommandFault));

        command_schema
    }

    /// Stop the threads.
    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);

        for handle in self.handles.drain(..) {
            handle.join().expect("Process handle should join.");
        }
    }

    /// Run the processes.
    ///
    /// # Returns
    /// Result indicating success or failure. If an error occurs, returns an
    /// Err with the error message.
    pub fn run_processes(&mut self) -> Result<(), String> {
        self.run_command_telemetry_server();

        let (sender_to_daq, receiver_to_daq) =
            DataAcquisitionProcess::create_sender_and_receiver_to_data_acquisition();
        self.controller.sender_to_daq = Some(sender_to_daq.clone());

        let sender_telemetry_to_control_loop = self.run_control_loop(&sender_to_daq)?;
        let sender_telemetry_to_power = self.run_power_system(&sender_to_daq)?;

        self.run_data_acquisition(
            &sender_telemetry_to_control_loop,
            &sender_telemetry_to_power,
            sender_to_daq,
            receiver_to_daq,
        )?;

        self.sender_to_telemetry_file_process = self.run_telemetry_file_process(None);

        // Drop the internal sender to the model. This is to let the self.step()
        // wakes up when all the senders are dropped once we stop the
        // application.
        self.sender_to_model = None;

        Ok(())
    }

    /// Run the command and telemetry servers.
    fn run_command_telemetry_server(&mut self) {
        // Run the servers
        let (mut server_gui, mut server_csc, receiver_from_tcp_gui, receiver_from_tcp_csc) =
            Model::create_servers(
                Path::new("config/parameters_app.yaml"),
                &self.commands,
                &self.host,
                self.ports["gui_command"],
                self.ports["gui_telemetry"],
                self.ports["csc_command"],
                self.ports["csc_telemetry"],
                &self.stop,
            );

        self.receivers_from_tcp
            .insert(Commander::GUI, Some(receiver_from_tcp_gui));
        self.receivers_from_tcp
            .insert(Commander::CSC, Some(receiver_from_tcp_csc));

        let (tcp_port_command_gui, tcp_port_telemetry_gui) = server_gui.run_servers();
        let (tcp_port_command_csc, tcp_port_telemetry_csc) = server_csc.run_servers();

        self.senders_to_tcp.insert(
            Commander::GUI,
            (
                server_gui.senders_to_tcp["command"].clone(),
                server_gui.senders_to_tcp["telemetry"].clone(),
            ),
        );
        self.senders_to_tcp.insert(
            Commander::CSC,
            (
                server_csc.senders_to_tcp["command"].clone(),
                server_csc.senders_to_tcp["telemetry"].clone(),
            ),
        );

        // Update the ports
        self.ports
            .insert("gui_command".to_string(), tcp_port_command_gui);
        self.ports
            .insert("gui_telemetry".to_string(), tcp_port_telemetry_gui);
        self.ports
            .insert("csc_command".to_string(), tcp_port_command_csc);
        self.ports
            .insert("csc_telemetry".to_string(), tcp_port_telemetry_csc);

        log::info!(
            "GUI command port: {tcp_port_command_gui}, GUI telemetry port: {tcp_port_telemetry_gui}."
        );
        log::info!(
            "CSC command port: {tcp_port_command_csc}, CSC telemetry port: {tcp_port_telemetry_csc}."
        );

        // Run the monitor loops
        self.run_monitor_loop(server_gui);
        self.run_monitor_loop(server_csc);
    }

    /// Create servers.
    ///
    /// # Arguments
    /// * `config_file` - Configuration file.
    /// * `commands` - Commands.
    /// * `host` - Host.
    /// * `port_command_gui` - Command port for the GUI.
    /// * `port_telemetry_gui` - Telemetry port for the GUI.
    /// * `port_command_csc` - Command port for the CSC.
    /// * `port_telemetry_csc` - Telemetry port for the CSC.
    /// * `stop` - Stop flag.
    ///
    /// # Returns
    /// * `CommandTelemetryServer` - GUI server.
    /// * `CommandTelemetryServer` - CSC server.
    /// * `Receiver<Value>` - Receiver from the GUI.
    /// * `Receiver<Value>` - Receiver from the CSC.
    #[allow(clippy::too_many_arguments)]
    fn create_servers(
        config_file: &Path,
        commands: &HashMap<String, Vec<String>>,
        host: &str,
        port_command_gui: i32,
        port_telemetry_gui: i32,
        port_command_csc: i32,
        port_telemetry_csc: i32,
        stop: &Arc<AtomicBool>,
    ) -> (
        CommandTelemetryServer,
        CommandTelemetryServer,
        Receiver<Value>,
        Receiver<Value>,
    ) {
        let timeout: i32 = get_parameter(config_file, "timeout");

        let (sender_from_tcp_gui, receiver_from_tcp_gui) = sync_channel(BOUND_SYNC_CHANNEL);
        let (sender_from_tcp_csc, receiver_from_tcp_csc) = sync_channel(BOUND_SYNC_CHANNEL);

        let mut server_gui = CommandTelemetryServer::new(
            Commander::GUI,
            host,
            port_command_gui,
            port_telemetry_gui,
            timeout as u64,
            stop,
            sender_from_tcp_gui,
        );
        let mut server_csc = CommandTelemetryServer::new(
            Commander::CSC,
            host,
            port_command_csc,
            port_telemetry_csc,
            timeout as u64,
            stop,
            sender_from_tcp_csc,
        );

        let all_commands: Vec<String> = commands
            .values()
            .flat_map(|commands| commands.iter())
            .cloned()
            .collect();
        for command in all_commands.iter() {
            server_gui.register_command(command);
            server_csc.register_command(command);
        }

        (
            server_gui,
            server_csc,
            receiver_from_tcp_gui,
            receiver_from_tcp_csc,
        )
    }

    /// Run the monitor loop.
    ///
    /// # Arguments
    /// * `server` - Command telemetry server.
    fn run_monitor_loop(&mut self, mut server: CommandTelemetryServer) {
        let handle = spawn(move || {
            server.run_monitor_loop();
        });

        self.handles.push(handle);
    }

    /// Run the control loop.
    ///
    /// # Arguments
    /// * `sender_to_daq` - The sender to the data acquisition.
    ///
    /// # Returns
    /// If successful, returns the telemetry sender to the control loop.
    /// Otherwise, returns an error message.
    fn run_control_loop(
        &mut self,
        sender_to_daq: &SyncSender<Value>,
    ) -> Result<SyncSender<TelemetryControlLoop>, String> {
        // Read the configuration file
        let config_file = Path::new("config/parameters_app.yaml");
        let is_mirror = get_parameter(config_file, "is_mirror");

        let mode = if is_mirror { "mirror" } else { "surrogate" };
        log::info!("The control parameters of the {mode} is applied.");

        // Run the control loop
        let mut control_loop_process = ControlLoopProcess::new(
            &self.controller.error_handler.config_control_loop,
            is_mirror,
            self.is_simulation_mode,
            sender_to_daq,
            self.sender_to_model
                .as_ref()
                .ok_or("Should have a telemetry sender to the model.")?,
            &self.stop,
        );

        self.controller.sender_to_control_loop =
            Some(control_loop_process.get_sender_to_control_loop());

        let sender_telemetry_to_control_loop =
            control_loop_process.get_sender_telemetry_to_control_loop();

        let handle = spawn(move || {
            control_loop_process.run();
        });

        self.handles.push(handle);

        Ok(sender_telemetry_to_control_loop)
    }

    /// Run the power system.
    ///
    /// # Arguments
    /// * `sender_to_daq` - The sender to the data acquisition.
    ///
    /// # Returns
    /// If successful, returns the telemetry sender to the power system.
    /// Otherwise, returns an error message.
    fn run_power_system(
        &mut self,
        sender_to_daq: &SyncSender<Value>,
    ) -> Result<SyncSender<TelemetryPower>, String> {
        let mut power_system_process = PowerSystemProcess::new(
            self.is_simulation_mode,
            sender_to_daq,
            self.sender_to_model
                .as_ref()
                .ok_or("Should have a telemetry sender to the model.")?,
            &self.stop,
        );

        self.controller.sender_to_power_system =
            Some(power_system_process.get_sender_to_power_system());

        let sender_telemetry_to_power_system =
            power_system_process.get_sender_telemetry_to_power_system();

        let handle = spawn(move || {
            power_system_process.run();
        });

        self.handles.push(handle);

        Ok(sender_telemetry_to_power_system)
    }

    /// Run the data acquisition process.
    ///
    /// # Arguments
    /// * `sender_telemetry_to_control_loop` - Sender of the telemetry to the control loop.
    /// * `sender_telemetry_to_power` - Sender of the telemetry to the power system.
    /// * `sender_to_daq` - Sender to the data acquisition process.
    /// * `receiver_to_daq` - Receiver to the data acquisition process.
    ///
    /// # Returns
    /// Result indicating success or failure. For the failure case, an error
    /// message is returned.
    ///
    /// # Panics
    /// This function will panic if it fails to set the realtime scheduler for
    /// the data acquisition thread.
    fn run_data_acquisition(
        &mut self,
        sender_telemetry_to_control_loop: &SyncSender<TelemetryControlLoop>,
        sender_telemetry_to_power: &SyncSender<TelemetryPower>,
        sender_to_daq: SyncSender<Value>,
        receiver_to_daq: Receiver<Value>,
    ) -> Result<(), String> {
        let mut daq = DataAcquisitionProcess::new(
            self.is_simulation_mode,
            sender_telemetry_to_control_loop,
            sender_telemetry_to_power,
            self.sender_to_model
                .as_ref()
                .ok_or("Should have a telemetry sender to the model.")?,
            sender_to_daq,
            receiver_to_daq,
            &self.stop,
        );

        #[cfg(feature = "realtime")]
        {
            unsafe {
                let param = sched_param {
                    sched_priority: sched_get_priority_max(SCHED_FIFO),
                };

                let handle = spawn(move || {
                    // Configure the spawned thread itself as realtime before
                    // starting the data acquisition process.
                    if pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0 {
                        panic!("Failed to set the realtime scheduler for data acquisition thread.");
                    }
                    daq.run();
                });

                self.handles.push(handle);

                Ok(())
            }
        }
        #[cfg(not(feature = "realtime"))]
        {
            let handle = spawn(move || {
                daq.run();
            });

            self.handles.push(handle);

            Ok(())
        }
    }

    /// Run the telemetry file process.
    ///
    /// # Arguments
    /// * `tempfile_path` - Optional path to the telemetry file. This is for
    ///   the test purpose only. If this is None, the telemetry file process
    ///   will be run according to the configuration file.
    ///
    /// # Returns
    /// The sender to the telemetry file process.
    fn run_telemetry_file_process(
        &mut self,
        tempfile_path: Option<&NamedTempFile>,
    ) -> Option<SyncSender<TelemetryFile>> {
        let config_file = Path::new("config/parameters_app.yaml");
        let is_telemetry_file_on = if tempfile_path.is_some() {
            true
        } else {
            get_parameter(config_file, "local_telemetry_file")
        };

        if is_telemetry_file_on {
            let log_directory: String = get_parameter(config_file, "log_directory");
            let basename: String = get_parameter(config_file, "local_telemetry_basename");
            let filepath_in_configuration = format!("{log_directory}/{basename}");

            let final_filepath = if let Some(path) = tempfile_path {
                path.path()
            } else {
                Path::new(&filepath_in_configuration)
            };

            let mut telemetry_file_process = TelemetryFileProcess::new(
                final_filepath,
                get_parameter(config_file, "local_telemetry_max_files"),
                get_parameter(config_file, "local_telemetry_bytes_limit"),
                get_parameter(config_file, "timeout"),
                &self.stop,
            );
            let sender = telemetry_file_process.get_sender_to_telemetry_file_process();

            let handle = spawn(move || {
                telemetry_file_process.run();
            });

            self.handles.push(handle);

            Some(sender)
        } else {
            None
        }
    }

    /// Step the model. This function has a blocking call to wait for the
    /// new telemetry.
    ///
    /// # Returns
    /// Result indicating success or failure. For the failure case, an error
    /// message is returned.
    pub fn step(&mut self) -> Result<(), String> {
        // Check the message from the GUI
        let commander_before_gui_command = self.controller.commander;
        let mut gui_has_valid_command = false;
        if let Some(receiver) = &self.receivers_from_tcp[&Commander::GUI] {
            if let Ok(message) = receiver.try_recv() {
                gui_has_valid_command = Self::process_message(
                    &mut self.controller,
                    &self.commands,
                    &self.controller_command_schema,
                    &message,
                    Commander::GUI,
                    self.senders_to_tcp[&Commander::GUI]
                        .0
                        .as_ref()
                        .ok_or("Should have a command/event sender to the GUI.")?,
                );
            }
        }

        let change_commander_from_gui_to_csc = (commander_before_gui_command == Commander::GUI)
            && (self.controller.commander == Commander::CSC);

        // Change the commander if the GUI has a valid command. But do not do
        // this if this is to switch the commander back to CSC.
        if gui_has_valid_command
            && (!change_commander_from_gui_to_csc)
            && (self.controller.commander != Commander::GUI)
        {
            self.controller.set_commander(Commander::GUI);
        }

        // Check the message from the CSC
        if let Some(receiver) = &self.receivers_from_tcp[&Commander::CSC] {
            if let Ok(message) = receiver.try_recv() {
                Self::process_message(
                    &mut self.controller,
                    &self.commands,
                    &self.controller_command_schema,
                    &message,
                    Commander::CSC,
                    self.senders_to_tcp[&Commander::CSC]
                        .0
                        .as_ref()
                        .ok_or("Should have a command/event sender to the CSC.")?,
                );
            }
        }

        // Check the telemetry message. Note the blocking call of the recv() is
        // used here. This is because the model should always get the telemetry
        // message regualarly if the processes of control loop and power system
        // are running.
        match self.receiver_to_model.recv() {
            Ok(telemetry) => {
                let mut all_events: Vec<Value> = Vec::new();
                if let Some(mut events) = telemetry.events {
                    self.process_subsystem_event(&events);
                    all_events.append(&mut events);
                }

                if let Some(telemetry_power) = telemetry.power {
                    // Check the power condition.
                    self.controller.error_handler.check_condition_power_system(
                        &telemetry_power,
                        self.controller.status.power_system[&PowerType::Communication]
                            .is_power_on(),
                        self.controller.status.power_system[&PowerType::Motor].is_power_on(),
                    );

                    // Update the internal status.
                    let mut events_power = self.update_status_telemetry_power(&telemetry_power);
                    all_events.append(&mut events_power);

                    // When the control loop mode is idle, only publish the
                    // power telemetry.
                    if self.controller.status.mode_control_loop == ClosedLoopControlMode::Idle {
                        self.publish_telemetry(telemetry_power.get_messages(self.telemetry_digit))?;
                    }

                    // Update the last effective telemetry.
                    self.controller.last_effective_telemetry.power = Some(telemetry_power);
                }

                if let Some(telemetry_control_loop) = telemetry.control_loop {
                    // The telemetry here is meaningful only when there is the
                    // communication power.
                    if self.controller.status.power_system[&PowerType::Communication].is_power_on()
                    {
                        // Check the system condition.
                        self.check_condition_control_loop(&telemetry_control_loop);

                        // Update the internal status.
                        let mut events_control_loop =
                            self.update_status_telemetry_control_loop(&telemetry_control_loop);
                        all_events.append(&mut events_control_loop);

                        // If the control loop mode is not idle, publish both
                        // control loop and power telemetry.
                        if self.controller.status.mode_control_loop != ClosedLoopControlMode::Idle {
                            let mut messages =
                                telemetry_control_loop.get_messages(self.telemetry_digit);
                            if let Some(telemetry_power) =
                                self.controller.last_effective_telemetry.power.as_ref()
                            {
                                messages.append(
                                    &mut telemetry_power.get_messages(self.telemetry_digit),
                                );

                                // Send the telemetry to the telemetry file
                                // process.
                                if let Some(sender) = &self.sender_to_telemetry_file_process {
                                    let _ = sender.try_send(TelemetryFile::new(
                                        telemetry_power,
                                        &telemetry_control_loop,
                                    ));
                                }
                            }

                            self.publish_telemetry(messages)?;
                        }

                        // Update the last effective telemetry.
                        self.controller.last_effective_telemetry.control_loop =
                            Some(telemetry_control_loop);
                    }
                }

                // Publish the error events.
                all_events.append(&mut self.controller.get_error_handler_events());

                // Publish the controller events.
                if self.controller.event_queue.has_event() {
                    all_events.append(&mut self.controller.event_queue.get_events_and_clear());
                }

                if !all_events.is_empty() {
                    self.publish_events(all_events)?;
                }

                if let Some(command_result) = telemetry.command_result {
                    // Check the sequencd id is -1 or not. If it is, this is
                    // the internal command.
                    if get_message_sequence_id(&command_result) != -1 {
                        if let Some(sender) = &self.senders_to_tcp[&self.controller.commander].0 {
                            let _ = sender.try_send(vec![command_result.clone()]);
                        }

                        // Update the last effective telemetry.
                        self.controller.last_effective_telemetry.command_result =
                            Some(command_result);
                    }
                }
            }

            Err(_) => {
                log::info!("All senders to the model are dropped.")
            }
        }

        Ok(())
    }

    /// Process the received message.
    ///
    /// # Arguments
    /// * `controller` - Controller.
    /// * `all_commands` - All commands.
    /// * `controller_command_schema` - Controller's command schema.
    /// * `message` - Message.
    /// * `source` - Commander.
    /// * `sender_to_tcp` - Sender to the TCP/IP.
    ///
    /// # Returns
    /// Is the valid command or not.
    fn process_message(
        controller: &mut Controller,
        all_commands: &HashMap<String, Vec<String>>,
        controller_command_schema: &CommandSchema,
        message: &Value,
        source: Commander,
        sender_to_tcp: &SyncSender<Vec<Value>>,
    ) -> bool {
        log::debug!("Process the message: {message}.");

        let name = get_message_name(message);
        if is_command(&name) {
            // Fail the command if the source is CSC but the commander is GUI
            if (controller.commander == Commander::GUI) && (source == Commander::CSC) {
                log::error!(
                    "The command {name} from CSC is rejected because the current commander is GUI."
                );
                let _ = sender_to_tcp.try_send(vec![acknowledge_command(
                    CommandStatus::Fail,
                    get_message_sequence_id(message),
                )]);

                return false;
            }

            // Process the command

            // Pass the data acquisition command to the data acquisition
            if all_commands["data_acquisition"].contains(&name) {
                if let Some(sender) = controller.sender_to_daq.as_ref() {
                    let _ = sender.try_send(message.clone());
                }

                return true;
            }

            // Pass the power command to the power system
            if all_commands["power"].contains(&name) {
                if let Some(sender) = controller.sender_to_power_system.as_ref() {
                    let _ = sender.try_send(message.clone());
                }

                return true;
            }

            // Pass the control-loop command to the control loop
            if all_commands["control_loop"].contains(&name) {
                if let Some(sender) = controller.sender_to_control_loop.as_ref() {
                    let _ = sender.try_send(message.clone());
                }

                return true;
            }

            // Command for the controller
            if all_commands["controller"].contains(&name) {
                let result =
                    controller_command_schema.execute(message, None, None, None, Some(controller));
                let _ = sender_to_tcp.try_send(vec![result]);

                return true;
            }

            // Should not arrive here
            return false;
        } else if is_telemetry(&name) {
            controller.update_external_elevation(message);
        } else if is_event(&name) {
            // At the moment, the control system does not require the event
            // from other telescope components.
        } else {
            // Connection status from command-telemetry server
            if name == "tcpIpConnected" {
                if let Some(is_connected) = message["isConnected"].as_bool() {
                    controller
                        .status
                        .update_connection_status(source, is_connected);
                    if is_connected {
                        let _ = sender_to_tcp.try_send(Self::get_welcome_messages(controller));
                    }
                }

                // Lost all the connections, transition to the safe mode and set
                // the related error code.
                if !controller.status.has_connection() {
                    log::info!("Lost all the connections. Transition to the safe mode.");

                    controller.error_handler.add_error(ErrorCode::FaultCrioComm);
                    controller.transition_to_safe_mode();
                }
            }
        }

        false
    }

    /// Update the status according to the new telemetry of power system.
    ///
    /// # Arguments
    /// * `telemetry` - Telemetry of the power system.
    ///
    /// # Returns
    /// The event messages.
    fn update_status_telemetry_power(&mut self, telemetry: &TelemetryPower) -> Vec<Value> {
        let mut events = Vec::new();

        // Update the digital output
        let digital_output = telemetry.digital_output;
        if let Some(()) = self
            .controller
            .update_internal_status_digital_output(digital_output)
        {
            events.push(Event::get_message_digital_output(digital_output));
        }

        // Update the digital input
        let digital_input = telemetry.digital_input;
        if let Some(()) = self
            .controller
            .update_internal_status_digital_input(digital_input)
        {
            events.push(Event::get_message_digital_input(digital_input));
        }

        // Update the interlock
        // Note we do not use the ErrorHandler.check_power_supply_health() here
        // because the logic here only considers the interlock itself instead of
        // the fault. That means the interlock can be triggered but this does
        // not consider to be a fault.
        let is_interlock_on = (digital_output & DigitalOutput::InterlockEnable.bit_value() == 0)
            | (digital_input & DigitalInput::InterlockPowerRelay.bit_value() != 0);
        if let Some(()) = self
            .controller
            .update_internal_status_interlock(is_interlock_on)
        {
            events.push(Event::get_message_interlock(is_interlock_on));
        }

        events
    }

    /// Check the condition of the control loop.
    ///
    /// # Arguments
    /// * `telemetry` - Telemetry of the control loop.
    fn check_condition_control_loop(&mut self, telemetry: &TelemetryControlLoop) {
        // Check the system condition.
        let is_closed_loop =
            self.controller.status.mode_control_loop == ClosedLoopControlMode::ClosedLoop;
        self.controller
            .error_handler
            .check_condition_control_loop(telemetry, is_closed_loop);

        // Put the control loop in the telemetry-only mode if there
        // is a fault and there is still the connection. Note that if there is
        // no connection, the system will be put in the safe mode (idle)
        // instead.
        let mode = self.controller.status.mode_control_loop;
        if self.controller.error_handler.has_fault()
            && self.controller.status.has_connection()
            && ((mode == ClosedLoopControlMode::OpenLoop)
                || (mode == ClosedLoopControlMode::ClosedLoop))
        {
            log::info!("There is a fault in the control system. Change the control mode to be telemetry only.");
            if self
                .controller
                .update_closed_loop_control_mode(ClosedLoopControlMode::TelemetryOnly)
                .is_none()
            {
                log::error!("Failed to change the control mode to be telemetry only when there is the fault. Stopping the control system...");

                self.stop();
            };
        }
    }

    /// Update the status according to the new telemetry of control loop.
    ///
    /// # Arguments
    /// * `telemetry` - Telemetry of the control loop.
    ///
    /// # Returns
    /// The event messages.
    fn update_status_telemetry_control_loop(
        &mut self,
        telemetry: &TelemetryControlLoop,
    ) -> Vec<Value> {
        let mut events = Vec::new();

        // Update the mirror is in position or not
        let is_in_position = telemetry.is_in_position;
        if let Some(()) = self
            .controller
            .update_internal_status_is_in_position(is_in_position)
        {
            events.push(Event::get_message_in_position(is_in_position));
        }

        events
    }

    /// Publish the telemetry.
    ///
    /// # Arguments
    /// * `messages` - Messages.
    ///
    /// # Returns
    /// Result of the publishment. True if the messages were published
    /// successfully, false otherwise. If an error occurs, return an Err with
    /// the error message.
    fn publish_telemetry(&self, messages: Vec<Value>) -> Result<bool, String> {
        // No connection or stop publishing telemetry, return immediately
        if (!self.is_connected()) || self.stop_publish_telemetry {
            return Ok(false);
        }

        // Publish the messages
        let (is_connected_gui, is_connected_csc) = self.get_connection_status();
        if is_connected_gui {
            let _ = self.senders_to_tcp[&Commander::GUI]
                .1
                .as_ref()
                .ok_or("Should have a telemetry sender to the GUI.")?
                .try_send(messages.clone());
        }
        if is_connected_csc {
            let _ = self.senders_to_tcp[&Commander::CSC]
                .1
                .as_ref()
                .ok_or("Should have a telemetry sender to the CSC.")?
                .try_send(messages);
        }

        Ok(true)
    }

    /// Check there is a connection or not.
    ///
    /// # Returns
    /// Is connected or not.
    fn is_connected(&self) -> bool {
        let (is_connected_gui, is_connected_csc) = self.get_connection_status();
        is_connected_gui || is_connected_csc
    }

    /// Get the connection status.
    ///
    /// # Returns
    /// Connection status. The first element is the GUI and the second element
    /// is the CSC.
    fn get_connection_status(&self) -> (bool, bool) {
        (
            self.controller.status.is_connected(Commander::GUI),
            self.controller.status.is_connected(Commander::CSC),
        )
    }

    /// Process the subsystem event.
    ///
    /// # Arguments
    /// * `events` - Events.
    fn process_subsystem_event(&mut self, events: &[Value]) {
        for event in events {
            let name = get_message_name(event);
            if name == "powerSystemState" {
                if self
                    .controller
                    .update_internal_status_power_system_and_check_error(event)
                    .is_none()
                {
                    log::debug!("Failed to update the power system status: {event}.");
                }
            } else if name == "closedLoopControlMode" {
                if self
                    .controller
                    .update_internal_status_mode_control_loop_and_set_daq_mode(event)
                    .is_none()
                {
                    log::debug!("Failed to update the closed-loop control mode: {event}.");
                }
            } else if name == "innerLoopControlMode" {
                if self
                    .controller
                    .update_internal_status_ilc_mode(event)
                    .is_none()
                {
                    log::debug!("Failed to update the inner-loop control mode: {event}.");
                }
            } else if name == "dataAcquisitionMode"
                && self
                    .controller
                    .update_internal_status_mode_data_acquisition(event)
                    .is_none()
            {
                log::debug!("Failed to update the data acquisition mode: {event}.");
            }
        }
    }

    /// Publish the events.
    ///
    /// # Arguments
    /// * `events` - Events.
    ///
    /// # Returns
    /// Result of the publishment. True if the messages were published
    /// successfully, false otherwise. If an error occurs, return an Err with
    /// the error message.
    fn publish_events(&self, events: Vec<Value>) -> Result<bool, String> {
        // No connection, return immediately
        if !self.is_connected() {
            return Ok(false);
        }

        // Publish the events
        let (is_connected_gui, is_connected_csc) = self.get_connection_status();
        if is_connected_gui {
            let _ = self.senders_to_tcp[&Commander::GUI]
                .0
                .as_ref()
                .ok_or("Should have a command sender to the GUI.")?
                .try_send(events.clone());
        }
        if is_connected_csc {
            let _ = self.senders_to_tcp[&Commander::CSC]
                .0
                .as_ref()
                .ok_or("Should have a command sender to the CSC.")?
                .try_send(events);
        }

        Ok(true)
    }

    /// Get the welcome messages.
    ///
    /// # Arguments
    /// * `controller` - Controller.
    ///
    /// # Returns
    /// Welcome messages.
    fn get_welcome_messages(controller: &Controller) -> Vec<Value> {
        let status = &controller.status;

        let power_system_communication = status.power_system[&PowerType::Communication];
        let power_system_motor = status.power_system[&PowerType::Motor];

        let ilc_data = &controller.error_handler.ilc;

        let config = &controller.error_handler.config_control_loop;

        let mut messages = vec![
            Event::get_message_tcp_ip_connected(true),
            Event::get_message_commandable_by_dds(controller.commander == Commander::CSC),
            Event::get_message_hardpoint_list(&config.hardpoints),
            Event::get_message_bypassed_actuator_ilcs(&config.bypassed_actuator_ilcs),
            Event::get_message_interlock(status.is_interlock_on),
            Event::get_message_inclination_telemetry_source(config.use_external_elevation_angle),
            Event::get_message_temperature_offset(&config.ref_temperature),
            Event::get_message_digital_input(status.digital_input),
            Event::get_message_digital_output(status.digital_output),
            Event::get_message_config(config, &controller.error_handler.config_power),
            Event::get_message_closed_loop_control_mode(status.mode_control_loop),
            Event::get_message_force_balance_system_status(
                status.mode_control_loop == ClosedLoopControlMode::ClosedLoop,
            ),
            Event::get_message_enabled_faults_mask(config.enabled_faults_mask),
            Event::get_message_summary_faults_status(status.summary_faults_status),
            Event::get_message_configuration_files(&config.filename),
            Event::get_message_power_system_state(
                PowerType::Communication,
                power_system_communication.is_power_on,
                power_system_communication.state,
            ),
            Event::get_message_power_system_state(
                PowerType::Motor,
                power_system_motor.is_power_on,
                power_system_motor.state,
            ),
            Event::get_message_limit_switch_status(
                &ilc_data["limit_switch_retract"],
                &ilc_data["limit_switch_extend"],
            ),
            Event::get_message_open_loop_max_limit(config.enable_open_loop_max_limit),
        ];

        status.ilc_modes.iter().enumerate().for_each(|(idx, mode)| {
            messages.push(Event::get_message_inner_loop_control_mode(idx as u8, *mode));
        });

        messages
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use serde_json::json;
    use std::net::{Shutdown, TcpStream};
    use std::sync::atomic::Ordering;
    use std::thread::sleep;
    use std::time::Duration;
    use tempfile::NamedTempFile;

    use crate::command::command_data_acquisition::CommandSetDataAcquisitionMode;
    use crate::constants::NUM_INNER_LOOP_CONTROLLER;
    use crate::enums::{DataAcquisitionMode, InnerLoopControlMode, PowerSystemState};
    use crate::mock::mock_constants::{
        TEST_DIGITAL_INPUT_NO_POWER, TEST_DIGITAL_INPUT_POWER_COMM,
        TEST_DIGITAL_INPUT_POWER_COMM_MOTOR, TEST_DIGITAL_OUTPUT_NO_POWER,
        TEST_DIGITAL_OUTPUT_POWER_COMM, TEST_DIGITAL_OUTPUT_POWER_COMM_MOTOR,
    };
    use crate::utility::client_read_specific_json;
    use ts_control_utils::{
        constants::{LOCAL_HOST, TERMINATOR},
        utility::{client_read_and_assert, client_read_json, client_write_and_sleep},
    };

    const MAX_TIME_WAIT_FOR_COMMAND_RESULT: i32 = 500;
    const SLEEP_TIME: u64 = 100;
    const MAX_TIMEOUT: u64 = 200;

    fn create_model() -> Model {
        let mut model = Model::new(true, LOCAL_HOST, 0, 0, 0, 0);

        model.controller.status.digital_input = TEST_DIGITAL_INPUT_NO_POWER;
        model.controller.status.digital_output = TEST_DIGITAL_OUTPUT_NO_POWER;

        model
    }

    fn create_tcp_clients(port_command: i32, port_telemetry: i32) -> (TcpStream, TcpStream) {
        (
            TcpStream::connect(format!("{}:{}", LOCAL_HOST, port_command))
                .expect("Tcp command stream should connect."),
            TcpStream::connect(format!("{}:{}", LOCAL_HOST, port_telemetry))
                .expect("Tcp telemetry stream should connect."),
        )
    }

    fn wait_for_connection(model: &mut Model) {
        for _ in 0..MAX_TIME_WAIT_FOR_COMMAND_RESULT {
            let _ = model.step();
            if model.is_connected() {
                break;
            }
        }
    }

    fn consume_welcome_messages(model: &Model, client: &mut TcpStream) -> Vec<Value> {
        let welcome_messages = Model::get_welcome_messages(&model.controller);
        let num_welcome_messages = welcome_messages.len();

        let mut messages = Vec::new();
        for _idx in 0..num_welcome_messages {
            messages.push(client_read_json(client, TERMINATOR));
        }

        messages
    }

    fn get_specific_message(messages: &[Value], name: &str) -> Option<Value> {
        for message in messages {
            if get_message_name(message) == name {
                return Some(message.clone());
            }
        }

        None
    }

    fn wait_for_command_result_and_reset(model: &mut Model) {
        step_until(model, |internal_model| {
            internal_model
                .controller
                .last_effective_telemetry
                .command_result
                .is_some()
        });
        model.controller.last_effective_telemetry.command_result = None;
    }

    fn step_until(model: &mut Model, condition: impl Fn(&Model) -> bool) {
        for _ in 0..MAX_TIME_WAIT_FOR_COMMAND_RESULT {
            let _ = model.step();
            if condition(model) {
                break;
            }
        }
    }

    fn step_few_times(model: &mut Model, steps: usize) {
        for _ in 0..steps {
            let _ = model.step();
        }
    }

    fn wait_for_data_acquisition_mode(model: &mut Model, expected_mode: DataAcquisitionMode) {
        step_until(model, |internal_model| {
            internal_model.controller.status.mode_data_acquisition == expected_mode
        })
    }

    fn run_until_powers_off(model: &mut Model) {
        let is_powered_off = |internal_model: &Model, power_type: PowerType| {
            let power_system = &internal_model.controller.status.power_system[&power_type];
            (!power_system.is_power_on()) && (power_system.state == PowerSystemState::PoweredOff)
        };

        step_until(model, |internal_model| {
            is_powered_off(internal_model, PowerType::Communication)
                && is_powered_off(internal_model, PowerType::Motor)
        });
    }

    #[test]
    fn test_new() {
        let model = create_model();

        assert_eq!(model.controller_command_schema.number_of_commands(), 14);
    }

    #[test]
    fn test_stop() {
        let mut model = create_model();

        model.stop();

        assert_eq!(model.stop.load(Ordering::Relaxed), true);
    }

    #[test]
    fn test_run_command_telemetry_server() {
        let mut model = create_model();

        model.run_command_telemetry_server();

        for (_, value) in &model.ports {
            assert_ne!(*value, 0);
        }

        model.stop();
    }

    #[test]
    fn test_run_control_loop() {
        let mut model = create_model();

        let (sender, _receiver) = sync_channel(BOUND_SYNC_CHANNEL);
        let _ = model.run_control_loop(&sender);

        model.stop();
    }

    #[test]
    fn test_run_power_system() {
        let mut model = create_model();

        let (sender, _receiver) = sync_channel(BOUND_SYNC_CHANNEL);
        let _ = model.run_power_system(&sender);

        model.stop();
    }

    #[test]
    fn test_run_data_acquisition() {
        let mut model = create_model();

        let (sender_telemetry_to_control_loop, _receiver_telemetry_to_control_loop) =
            sync_channel(BOUND_SYNC_CHANNEL);
        let (sender_telemetry_to_power, _receiver_telemetry_to_power) =
            sync_channel(BOUND_SYNC_CHANNEL);
        let (sender_to_daq, receiver_to_daq) = sync_channel(BOUND_SYNC_CHANNEL);

        let _ = model.run_data_acquisition(
            &sender_telemetry_to_control_loop,
            &sender_telemetry_to_power,
            sender_to_daq,
            receiver_to_daq,
        );

        model.stop();
    }

    #[test]
    fn test_run_telemetry_file_process() {
        let mut model = create_model();
        let temp_file = NamedTempFile::new().unwrap();

        let sender = model.run_telemetry_file_process(Some(&temp_file));

        assert!(sender.is_some());

        model.stop();
        temp_file.close().unwrap();
    }

    #[test]
    fn test_publish_telemetry_connection_off() {
        let model = create_model();

        let telemetry = TelemetryPower::new();
        let did_something = model.publish_telemetry(telemetry.get_messages(model.telemetry_digit));

        assert!(!did_something.unwrap());
    }

    #[test]
    fn test_publish_telemetry_connection_on() {
        let mut model = create_model();
        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (_client_command, mut client_telemetry) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);

        // Write the telemetry message
        let telemetry = TelemetryPower::new();
        let did_something = model.publish_telemetry(telemetry.get_messages(model.telemetry_digit));

        client_read_and_assert(&mut client_telemetry,"{\"commCurrent\":0.0,\"commVoltage\":0.0,\"id\":\"powerStatusRaw\",\"motorCurrent\":0.0,\"motorVoltage\":0.0}\r\n",
        );
        client_read_and_assert(&mut client_telemetry,"{\"commCurrent\":0.0,\"commVoltage\":0.0,\"id\":\"powerStatus\",\"motorCurrent\":0.0,\"motorVoltage\":0.0}\r\n",
        );

        assert!(did_something.unwrap());

        model.stop();
    }

    #[test]
    fn test_publish_events_connection_on() {
        let mut model = create_model();
        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command, _client_telemetry) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);
        consume_welcome_messages(&model, &mut client_command);

        // Write the event
        let did_something = model.publish_events(vec![
            Event::get_message_in_position(true),
            Event::get_message_in_position(false),
        ]);

        client_read_and_assert(
            &mut client_command,
            "{\"id\":\"m2AssemblyInPosition\",\"inPosition\":true}\r\n",
        );
        client_read_and_assert(
            &mut client_command,
            "{\"id\":\"m2AssemblyInPosition\",\"inPosition\":false}\r\n",
        );

        assert!(did_something.unwrap());

        model.stop();
    }

    #[test]
    fn test_run_processes_and_power_communication() {
        let mut model = create_model();
        model.stop_publish_telemetry = true;

        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command_gui, _client_telemetry_gui) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);
        consume_welcome_messages(&model, &mut client_command_gui);

        // Issue a command to the power on the system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":1,\"status\":true,\"powerType\":2}\r\n",
            SLEEP_TIME,
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"ack\",\"sequence_id\":1}\r\n",
        );

        wait_for_command_result_and_reset(&mut model);

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"commandableByDDS\",\"state\":false}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"powerSystemState\",\"powerType\":2,\"state\":3,\"status\":true}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!("{{\"id\":\"digitalOutput\",\"value\":{TEST_DIGITAL_OUTPUT_POWER_COMM}}}\r\n"),
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"powerSystemState\",\"powerType\":2,\"state\":4,\"status\":true}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!(
                "{{\"id\":\"digitalOutput\",\"value\":{}}}\r\n",
                TEST_DIGITAL_OUTPUT_POWER_COMM
                    - DigitalOutput::ResetCommunicationBreakers.bit_value()
            ),
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!("{{\"id\":\"digitalOutput\",\"value\":{TEST_DIGITAL_OUTPUT_POWER_COMM}}}\r\n"),
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!("{{\"id\":\"digitalInput\",\"value\":{TEST_DIGITAL_INPUT_POWER_COMM}}}\r\n"),
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"powerSystemState\",\"powerType\":2,\"state\":5,\"status\":true}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"success\",\"sequence_id\":1}\r\n",
        );

        // Check the power system status
        let power_system = model
            .controller
            .status
            .power_system
            .get(&PowerType::Communication)
            .unwrap();

        assert!(power_system.is_power_on);
        assert_eq!(power_system.state, PowerSystemState::PoweredOn);

        // Issue a command to the power off the system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":2,\"status\":false,\"powerType\":2}\r\n",
            SLEEP_TIME,
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"ack\",\"sequence_id\":2}\r\n",
        );

        wait_for_command_result_and_reset(&mut model);

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"powerSystemState\",\"powerType\":2,\"state\":6,\"status\":false}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!("{{\"id\":\"digitalOutput\",\"value\":{TEST_DIGITAL_OUTPUT_NO_POWER}}}\r\n"),
        );

        client_read_and_assert(
            &mut client_command_gui,
            &format!("{{\"id\":\"digitalInput\",\"value\":{TEST_DIGITAL_INPUT_NO_POWER}}}\r\n"),
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"powerSystemState\",\"powerType\":2,\"state\":2,\"status\":false}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"success\",\"sequence_id\":2}\r\n",
        );

        // Check the power system status
        let power_system = model
            .controller
            .status
            .power_system
            .get(&PowerType::Communication)
            .unwrap();

        assert!(!power_system.is_power_on);
        assert_eq!(power_system.state, PowerSystemState::PoweredOff);

        model.stop();
    }

    #[test]
    fn test_run_processes_and_transition_to_closed_loop_control() {
        let mut model = create_model();
        model.stop_publish_telemetry = true;

        // Modify the control frequency here to avoid the cRIO timing error
        // in the ErrorHandler.check_cycle_time().
        model
            .controller
            .error_handler
            .config_control_loop
            .control_frequency = 1.0;

        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command_gui, _client_telemetry_gui) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);
        consume_welcome_messages(&model, &mut client_command_gui);

        // Issue a command to the power on the communication system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":1,\"status\":true,\"powerType\":2}\r\n",
            SLEEP_TIME,
        );

        wait_for_command_result_and_reset(&mut model);

        // Check the communication power system status
        assert!(model.controller.status.power_system[&PowerType::Communication].is_power_on());

        // Issue a command to the power on the motor system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":2,\"status\":true,\"powerType\":1}\r\n",
            SLEEP_TIME,
        );

        wait_for_command_result_and_reset(&mut model);

        // Check the motor power system status
        assert!(model.controller.status.power_system[&PowerType::Motor].is_power_on());

        // Check the system staus
        let status = &model.controller.status;

        assert_eq!(status.digital_output, TEST_DIGITAL_OUTPUT_POWER_COMM_MOTOR);
        assert_eq!(status.digital_input, TEST_DIGITAL_INPUT_POWER_COMM_MOTOR);
        assert!(!status.is_interlock_on);

        assert_eq!(
            client_read_specific_json(&mut client_command_gui, TERMINATOR, "interlock"),
            json!({"id": "interlock", "state": false})
        );

        // Enable the ILCs (skip the state transtions)
        let addresses: Vec<usize> = (0..NUM_INNER_LOOP_CONTROLLER).collect();

        client_write_and_sleep(
            &mut client_command_gui,
            &format!(
                "{{\"id\":\"cmd_setInnerLoopControlMode\",\"sequence_id\":3,\"mode\":3,\"addresses\":{:?}}}\r\n", addresses
            ),
            SLEEP_TIME,
        );

        wait_for_command_result_and_reset(&mut model);

        let bypassed_ilcs = &model
            .controller
            .error_handler
            .config_control_loop
            .bypassed_actuator_ilcs;
        assert!(model.controller.status.are_ilc_enabled(bypassed_ilcs));

        // Check the current data acquisition mode
        assert_eq!(
            model.controller.status.mode_data_acquisition,
            DataAcquisitionMode::Idle
        );

        // Set the open-loop mode (skip the telemetry mode)
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_setClosedLoopControlMode\",\"sequence_id\":4,\"mode\":3}\r\n",
            SLEEP_TIME,
        );

        wait_for_command_result_and_reset(&mut model);

        assert_eq!(
            model.controller.status.mode_control_loop,
            ClosedLoopControlMode::OpenLoop
        );

        wait_for_data_acquisition_mode(&mut model, DataAcquisitionMode::Telemetry);

        assert_eq!(
            model.controller.status.mode_data_acquisition,
            DataAcquisitionMode::Telemetry
        );

        // Turn on the force balance system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_switchForceBalanceSystem\",\"sequence_id\":5,\"status\":true}\r\n",
            SLEEP_TIME,
        );

        step_until(&mut model, |internal_model| {
            internal_model.controller.status.mode_control_loop == ClosedLoopControlMode::ClosedLoop
        });

        assert_eq!(
            model.controller.status.mode_control_loop,
            ClosedLoopControlMode::ClosedLoop
        );

        wait_for_data_acquisition_mode(&mut model, DataAcquisitionMode::ClosedLoopControl);

        assert_eq!(
            model.controller.status.mode_data_acquisition,
            DataAcquisitionMode::ClosedLoopControl
        );

        // Wait for the mirror to be in position
        loop {
            let _ = model.step();

            if let Some(telemetry) = &model.controller.last_effective_telemetry.control_loop {
                if telemetry.is_in_position {
                    break;
                }
            }
        }

        assert_eq!(
            client_read_specific_json(&mut client_command_gui, TERMINATOR, "m2AssemblyInPosition"),
            json!({"id": "m2AssemblyInPosition", "inPosition": true})
        );

        // Turn off the force balance system
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_switchForceBalanceSystem\",\"sequence_id\":6,\"status\":false}\r\n",
            SLEEP_TIME,
        );

        step_until(&mut model, |internal_model| {
            internal_model.controller.status.mode_control_loop == ClosedLoopControlMode::OpenLoop
        });

        assert_eq!(
            model.controller.status.mode_control_loop,
            ClosedLoopControlMode::OpenLoop
        );

        wait_for_data_acquisition_mode(&mut model, DataAcquisitionMode::Telemetry);

        assert_eq!(
            model.controller.status.mode_data_acquisition,
            DataAcquisitionMode::Telemetry
        );

        model.stop();
    }

    #[test]
    fn test_run_processes_and_transition_to_safe_mode() {
        let mut model = create_model();
        model.stop_publish_telemetry = true;

        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command_gui, client_telemetry_gui) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);
        consume_welcome_messages(&model, &mut client_command_gui);

        // Power on the communication and motor systems
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":1,\"status\":true,\"powerType\":2}\r\n",
            SLEEP_TIME,
        );
        wait_for_command_result_and_reset(&mut model);

        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_power\",\"sequence_id\":2,\"status\":true,\"powerType\":1}\r\n",
            SLEEP_TIME,
        );
        wait_for_command_result_and_reset(&mut model);

        // Check the communication and motor power system status
        assert!(model.controller.status.power_system[&PowerType::Communication].is_power_on());
        assert!(model.controller.status.power_system[&PowerType::Motor].is_power_on());

        // Enable the ILCs (skip the state transtions)
        let addresses: Vec<usize> = (0..NUM_INNER_LOOP_CONTROLLER).collect();

        client_write_and_sleep(
            &mut client_command_gui,
            &format!(
                "{{\"id\":\"cmd_setInnerLoopControlMode\",\"sequence_id\":3,\"mode\":3,\"addresses\":{:?}}}\r\n", addresses
            ),
            SLEEP_TIME,
        );
        wait_for_command_result_and_reset(&mut model);

        let bypassed_ilcs = &model
            .controller
            .error_handler
            .config_control_loop
            .bypassed_actuator_ilcs;
        assert!(model.controller.status.are_ilc_enabled(bypassed_ilcs));

        // Set the open-loop mode (skip the telemetry mode)
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_setClosedLoopControlMode\",\"sequence_id\":4,\"mode\":3}\r\n",
            SLEEP_TIME,
        );
        wait_for_command_result_and_reset(&mut model);

        assert_eq!(
            model.controller.status.mode_control_loop,
            ClosedLoopControlMode::OpenLoop
        );

        // Client disconnects the servers
        let _ = client_command_gui.shutdown(Shutdown::Both);
        let _ = client_telemetry_gui.shutdown(Shutdown::Both);

        // Wait for the power systems to be powered off
        run_until_powers_off(&mut model);

        // Check the system status
        let status = &model.controller.status;

        for idx in 0..NUM_INNER_LOOP_CONTROLLER {
            assert_eq!(status.ilc_modes[idx], InnerLoopControlMode::Unknown);
        }
        assert_eq!(status.mode_control_loop, ClosedLoopControlMode::Idle);

        model.stop();
    }

    #[test]
    fn test_run_processes_and_update_elevation_angle() {
        let mut model = create_model();
        model.controller.status.update_power_system(
            PowerType::Communication,
            true,
            PowerSystemState::PoweredOn,
        );

        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command_csc, mut client_telemetry_csc) =
            create_tcp_clients(model.ports["csc_command"], model.ports["csc_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);

        // Power on the communication system and set the data acquisition mode
        // to telemetry
        client_write_and_sleep(
            &mut client_command_csc,
            "{\"id\":\"cmd_power\",\"sequence_id\":1,\"status\":true,\"powerType\":2}\r\n",
            SLEEP_TIME,
        );
        wait_for_command_result_and_reset(&mut model);

        if let Some(sender) = model.controller.sender_to_daq.as_ref() {
            let _ = sender.try_send(json!(
                {
                    "id": CommandSetDataAcquisitionMode.name(),
                    "mode": DataAcquisitionMode::Telemetry as u8,
                }
            ));
        }

        // Write the telemetry of the external elevation angle.
        client_write_and_sleep(
            &mut client_telemetry_csc,
            "{\"id\":\"tel_elevation\",\"compName\":\"mtmount\",\"actualPosition\":12.34}\r\n",
            SLEEP_TIME,
        );

        let max_num = 100;
        let mut idx = 0;
        for _ in 0..max_num {
            let _ = model.step();
            if let Some(telemetry) = &model.controller.last_effective_telemetry.control_loop {
                if telemetry.inclinometer["external"] == 12.34 {
                    break;
                }
            }

            idx += 1;
        }

        assert!(idx < max_num);

        model.stop();
    }

    #[test]
    fn test_run_processes_and_step_gui_become_commander() {
        let mut model = create_model();

        let _ = model.run_processes();

        // Create the clients to connect the servers
        let (mut client_command_gui, _client_telemetry_gui) =
            create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

        let (mut client_command_csc, _client_telemetry_csc) =
            create_tcp_clients(model.ports["csc_command"], model.ports["csc_telemetry"]);

        sleep(Duration::from_millis(MAX_TIMEOUT));

        wait_for_connection(&mut model);
        consume_welcome_messages(&model, &mut client_command_gui);
        consume_welcome_messages(&model, &mut client_command_csc);

        // Issue a command
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_clearErrors\",\"sequence_id\":1}\r\n",
            SLEEP_TIME,
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"ack\",\"sequence_id\":1}\r\n",
        );

        step_few_times(&mut model, 5);

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"success\",\"sequence_id\":1}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"commandableByDDS\",\"state\":false}\r\n",
        );

        // Commander should change to the GUI.
        assert_eq!(model.controller.commander, Commander::GUI);

        // Command from the CSC should fail.
        client_read_and_assert(
            &mut client_command_csc,
            "{\"id\":\"commandableByDDS\",\"state\":false}\r\n",
        );

        client_write_and_sleep(
            &mut client_command_csc,
            "{\"id\":\"cmd_clearErrors\",\"sequence_id\":2}\r\n",
            SLEEP_TIME,
        );

        client_read_and_assert(
            &mut client_command_csc,
            "{\"id\":\"ack\",\"sequence_id\":2}\r\n",
        );

        // The rejected command is replied directly by the model.
        step_few_times(&mut model, 5);

        client_read_and_assert(
            &mut client_command_csc,
            "{\"id\":\"fail\",\"sequence_id\":2}\r\n",
        );

        // Change the commander to the CSC again.
        client_write_and_sleep(
            &mut client_command_gui,
            "{\"id\":\"cmd_switchCommandSource\",\"isRemote\":true,\"sequence_id\":2}\r\n",
            SLEEP_TIME,
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"ack\",\"sequence_id\":2}\r\n",
        );

        // The controller's command is executed by the model directly.
        step_until(&mut model, |internal_model| {
            internal_model.controller.commander == Commander::CSC
        });

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"success\",\"sequence_id\":2}\r\n",
        );

        client_read_and_assert(
            &mut client_command_gui,
            "{\"id\":\"commandableByDDS\",\"state\":true}\r\n",
        );

        // Commander should change to the CSC.
        assert_eq!(model.controller.commander, Commander::CSC);

        // Check the CSC gets this new event
        client_read_and_assert(
            &mut client_command_csc,
            "{\"id\":\"commandableByDDS\",\"state\":true}\r\n",
        );

        model.stop();
    }

    #[test]
    fn test_update_status_telemetry_power() {
        let mut telemetry = TelemetryPower::new();
        telemetry.digital_output = TEST_DIGITAL_OUTPUT_POWER_COMM_MOTOR;
        telemetry.digital_input = TEST_DIGITAL_INPUT_POWER_COMM_MOTOR;

        let mut model = create_model();

        let events = model.update_status_telemetry_power(&telemetry);

        assert_eq!(
            events,
            vec![
                Event::get_message_digital_output(TEST_DIGITAL_OUTPUT_POWER_COMM_MOTOR),
                Event::get_message_digital_input(TEST_DIGITAL_INPUT_POWER_COMM_MOTOR),
                Event::get_message_interlock(false),
            ]
        );
    }

    #[test]
    fn test_update_status_telemetry_control_loop() {
        let mut telemetry = TelemetryControlLoop::new();
        telemetry.is_in_position = true;

        let mut model = create_model();

        let events = model.update_status_telemetry_control_loop(&telemetry);

        assert_eq!(events, vec![Event::get_message_in_position(true),]);
    }

    #[test]
    fn test_get_welcome_messages() {
        let model = create_model();

        let messages = Model::get_welcome_messages(&model.controller);

        assert_eq!(messages.len(), 103);
    }

    #[test]
    fn test_get_welcome_messages_multiple_times_connection() {
        let mut model = create_model();
        model.stop_publish_telemetry = true;

        let _ = model.run_processes();

        for idx in 0..2 {
            // Create the clients to connect the servers
            let (mut client_command, _client_telemetry) =
                create_tcp_clients(model.ports["gui_command"], model.ports["gui_telemetry"]);

            sleep(Duration::from_millis(MAX_TIMEOUT));

            wait_for_connection(&mut model);

            let messages = consume_welcome_messages(&model, &mut client_command);
            assert_eq!(messages.len(), 103);

            // Check the summary faults status message
            let message = get_specific_message(&messages, "summaryFaultsStatus");

            let summary_faults_status = message.unwrap()["status"].as_u64().unwrap();
            if idx == 0 {
                assert_eq!(summary_faults_status, 0);
            } else {
                assert_eq!(summary_faults_status, ErrorCode::FaultCrioComm.bit_value());
            }

            // Client disconnects the servers
            let _ = client_command.shutdown(Shutdown::Both);
            let _ = _client_telemetry.shutdown(Shutdown::Both);

            sleep(Duration::from_millis(MAX_TIMEOUT));
        }

        model.stop();
    }
}
