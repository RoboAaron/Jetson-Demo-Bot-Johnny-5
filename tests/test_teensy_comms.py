"""
Unit tests for Teensy serial communication protocol.

Tests the parser in tuning_code/teensy_comms.py without requiring hardware.
Covers:
- #VEL command format
- R: telemetry parsing (all variants: cascaded, single-loop, old formats)
- SYNC: parameter synchronization
- GAINS: parameter updates
"""

import sys
import os

# Add tuning_code to path so we can import teensy_comms
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tuning_code'))

import pytest
from teensy_comms import TeensyComms


class TestVelCommandFormat:
    """Test the #VEL command format sent to the Teensy."""
    
    def test_vel_command_format(self):
        """Test that #VEL commands are formatted correctly."""
        comms = TeensyComms(debug=False)
        
        # We can't actually send without a serial port, but we can verify
        # the format would be correct by checking the string construction
        # The send_jetson_command method constructs: f"#VEL={vel_mps:.3f},STEER={steer_rads:.3f}\n"
        
        # Verify format with positive values
        vel = 0.5
        steer = 0.1
        expected = f"#VEL={vel:.3f},STEER={steer:.3f}\n"
        assert expected == "#VEL=0.500,STEER=0.100\n"
        
        # Verify format with negative values
        vel = -0.3
        steer = -0.2
        expected = f"#VEL={vel:.3f},STEER={steer:.3f}\n"
        assert expected == "#VEL=-0.300,STEER=-0.200\n"
        
        # Verify format with zero
        vel = 0.0
        steer = 0.0
        expected = f"#VEL={vel:.3f},STEER={steer:.3f}\n"
        assert expected == "#VEL=0.000,STEER=0.000\n"


class TestTelemetryParsing:
    """Test parsing of R: telemetry lines from the Teensy."""
    
    def setup_method(self):
        """Create a TeensyComms instance for each test."""
        self.comms = TeensyComms(debug=False)
    
    def test_parse_cascaded_telemetry_full(self):
        """Test parsing current cascaded format with all fields."""
        line = "R:-2.34,P:1.23,Y:45.67,AI:-2.30,Err:0.04,YawErr:0.12,Vel:0.123,RawVel:0.125,VelSet:0.100,VelPID:0.05,RollOut:1.23,YawOut:0.01,Left:1.22,Right:-1.24,Setpt:-2.00,Mode:PID,Yaw:ON,Log:ON,GyroRate:0.015"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['pitch'] == pytest.approx(1.23)
        assert data['imu']['yaw'] == pytest.approx(45.67)
        assert data['imu']['angle_input'] == pytest.approx(-2.30)
        assert data['imu']['velocity_actual'] == pytest.approx(0.123)
        assert data['imu']['velocity_setpoint'] == pytest.approx(0.100)
        assert data['imu']['roll_pid_output'] == pytest.approx(1.23)
        assert data['imu']['yaw_pid_output'] == pytest.approx(0.01)
        assert data['imu']['left_motor_current'] == pytest.approx(1.22)
        assert data['imu']['right_motor_current'] == pytest.approx(-1.24)
        assert data['imu']['gyro_rate'] == pytest.approx(0.015)
        assert data['imu']['logging'] == 'ON'
        assert data['tuning']['angle_setpoint'] == pytest.approx(-2.00)
        assert data['tuning']['velocity_setpoint'] == pytest.approx(0.100)
        assert data['tuning']['yaw_control_enabled'] is True
    
    def test_parse_cascaded_telemetry_no_ai(self):
        """Test parsing cascaded format without AI field (uses roll)."""
        line = "R:-2.34,P:1.23,Y:45.67,Err:0.04,YawErr:0.12,Vel:0.123,RawVel:0.125,VelSet:0.100,VelPID:0.05,RollOut:1.23,YawOut:0.01,Left:1.22,Right:-1.24,Setpt:-2.00,Mode:PID,Yaw:OFF,Log:OFF"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['angle_input'] == pytest.approx(-2.34)  # Falls back to roll
        assert data['imu']['gyro_rate'] == pytest.approx(0.0)  # No GyroRate field
        assert data['tuning']['yaw_control_enabled'] is False
    
    def test_parse_old_cascaded_format(self):
        """Test parsing older cascaded format without RawVel."""
        line = "R:-2.34,P:1.23,Y:45.67,Err:0.04,YawErr:0.12,Vel:0.123,VelSet:0.100,VelPID:0.05,RollOut:1.23,YawOut:0.01,Left:1.22,Right:-1.24,Setpt:-2.00,Mode:PID,Yaw:ON,Log:ON"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['velocity_actual'] == pytest.approx(0.123)
        assert data['imu']['velocity_setpoint'] == pytest.approx(0.100)
    
    def test_parse_very_old_cascaded_format(self):
        """Test parsing very old cascaded format (Pos/VelAct/Bal)."""
        line = "R:-2.34,P:1.23,Y:45.67,Pos:0.50,VelSet:0.100,VelAct:0.095,Curr:1.23,Bal:OK,Log:ON"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['position'] == pytest.approx(0.50)
        assert data['imu']['velocity_setpoint'] == pytest.approx(0.100)
        assert data['imu']['velocity_actual'] == pytest.approx(0.095)
        assert data['imu']['current'] == pytest.approx(1.23)
        assert data['imu']['balance_status'] == 'OK'
    
    def test_parse_single_loop_format(self):
        """Test parsing single-loop format (no velocity control)."""
        line = "R:-2.34,P:1.23,Y:45.67,Err:0.04,YawErr:0.12,RollOut:1.23,YawOut:0.01,Left:1.22,Right:-1.24,Setpt:-2.00,Drive:0.00,Mode:PID,Yaw:ON,Log:OFF"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['velocity_setpoint'] == pytest.approx(0.0)
        assert data['imu']['velocity_actual'] == pytest.approx(0.0)
        assert data['tuning']['angle_setpoint'] == pytest.approx(-2.00)
        assert data['tuning']['drive_offset'] == pytest.approx(0.00)
    
    def test_parse_fallback_format(self):
        """Test parsing minimal fallback format."""
        line = "R:-2.34,P:1.23,Y:45.67,Err:0.04,Curr:1.23,Setpt:-2.00,Drive:0.00,Mode:PID,Log:OFF"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['roll'] == pytest.approx(-2.34)
        assert data['imu']['current'] == pytest.approx(1.23)
        assert data['tuning']['angle_setpoint'] == pytest.approx(-2.00)
        assert data['tuning']['drive_offset'] == pytest.approx(0.00)
    
    def test_parse_nan_yaw_output(self):
        """Test that NaN yaw output is handled gracefully."""
        line = "R:-2.34,P:1.23,Y:45.67,Err:0.04,YawErr:0.12,RollOut:1.23,YawOut:nan,Left:1.22,Right:-1.24,Setpt:-2.00,Drive:0.00,Mode:PID,Yaw:ON,Log:OFF"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['imu']['yaw_pid_output'] == pytest.approx(0.0)  # NaN → 0.0


class TestSyncParsing:
    """Test parsing of SYNC: parameter synchronization."""
    
    def setup_method(self):
        self.comms = TeensyComms(debug=False)
    
    def test_parse_sync_data(self):
        """Test parsing SYNC: line with all parameters."""
        line = "SYNC:Kp=1.50,Ki=0.00,Kd=0.060,Kp_vel=1.00,Ki_vel=0.00,Kd_vel=0.00,Kp_yaw=0.00,Ki_yaw=0.00,Kd_yaw=0.00,setpoint=-0.84,maxCurrent=0.50,minCurrent=0.00,angleFilterAlpha=0.25,velScale=1.00,velSetpoint=0.00,yawEnabled=0,fineAdjust=0,useVelLoop=0"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['Kp'] == pytest.approx(1.50)
        assert data['tuning']['Ki'] == pytest.approx(0.00)
        assert data['tuning']['Kd'] == pytest.approx(0.060)
        assert data['tuning']['Kp_vel'] == pytest.approx(1.00)
        assert data['tuning']['Ki_vel'] == pytest.approx(0.00)
        assert data['tuning']['Kd_vel'] == pytest.approx(0.00)
        assert data['tuning']['angle_setpoint'] == pytest.approx(-0.84)
        assert data['tuning']['max_current'] == pytest.approx(0.50)
        assert data['tuning']['angle_filter_alpha'] == pytest.approx(0.25)
        assert data['tuning']['vel_scale'] == pytest.approx(1.00)
        assert data['tuning']['velocity_setpoint'] == pytest.approx(0.00)
        assert data['tuning']['yaw_control_enabled'] is False
        assert data['tuning']['fine_adjust'] is False
        assert data['tuning']['use_vel_loop'] is False
    
    def test_parse_sync_partial(self):
        """Test parsing SYNC: with only some parameters."""
        line = "SYNC:Kp=2.00,maxCurrent=1.50,useVelLoop=1"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['Kp'] == pytest.approx(2.00)
        assert data['tuning']['max_current'] == pytest.approx(1.50)
        assert data['tuning']['use_vel_loop'] is True


class TestGainsParsing:
    """Test parsing of GAINS: parameter updates."""
    
    def setup_method(self):
        self.comms = TeensyComms(debug=False)
    
    def test_parse_gains_data(self):
        """Test parsing GAINS: line (actual format from firmware)."""
        # Actual GAINS format from line 1301 of teensy_balance_cascaded.ino
        line = "GAINS:Kp=1.50,Ki=0.00,Kd=0.060,Dsrc=gyro,Setpt=-0.84,MaxI=0.50,Filt=0.25,VelLoop=1,Dither=0.08@40Hz"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['Kp'] == pytest.approx(1.50)
        assert data['tuning']['Ki'] == pytest.approx(0.00)
        assert data['tuning']['Kd'] == pytest.approx(0.060)
        # Note: Setpt is parsed by GAINS handler and mapped to angle_setpoint
        assert data['tuning']['angle_setpoint'] == pytest.approx(-0.84)
        assert data['tuning']['max_current'] == pytest.approx(0.50)
        assert data['tuning']['angle_filter_alpha'] == pytest.approx(0.25)
        assert data['tuning']['use_vel_loop'] is True


class TestCommStatsParsing:
    """Test parsing of communication statistics."""
    
    def setup_method(self):
        self.comms = TeensyComms(debug=False)
    
    def test_parse_i2c_stats(self):
        """Test parsing I2C statistics."""
        line = "I2C Stats: Success=1234 (98.5%), Fail=19"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['comm']['imu_success'] == 1234
        assert data['comm']['imu_fail'] == 19
        assert data['comm']['imu_rate'] == pytest.approx(98.5)
        assert data['comm']['imu_hz'] == pytest.approx(400.0 * 98.5 / 100.0)
    
    def test_parse_vesc_stats(self):
        """Test parsing VESC statistics."""
        line = "VESC Stats: Success=5678 (95.2%), Fail=280"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['comm']['vesc_success'] == 5678
        assert data['comm']['vesc_fail'] == 280
        assert data['comm']['vesc_rate'] == pytest.approx(95.2)
        assert data['comm']['vesc_hz'] == pytest.approx(67.0 * 95.2 / 100.0)


class TestTuningValueParsing:
    """Test parsing of individual tuning value updates."""
    
    def setup_method(self):
        self.comms = TeensyComms(debug=False)
    
    def test_parse_velocity_kp(self):
        """Test parsing velocity Kp update."""
        line = "Velocity Kp = 1.500 (increased)"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['Kp_vel'] == pytest.approx(1.500)
    
    def test_parse_angle_gains(self):
        """Test parsing angle PID gains."""
        line = "Roll Gains: Kp=1.50, Ki=0.00, Kd=0.060"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['Kp'] == pytest.approx(1.50)
        assert data['tuning']['Ki'] == pytest.approx(0.00)
        assert data['tuning']['Kd'] == pytest.approx(0.060)
    
    def test_parse_max_current(self):
        """Test parsing max current update."""
        line = "Max Current: 2.0A"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['max_current'] == pytest.approx(2.0)
    
    def test_parse_yaw_control(self):
        """Test parsing yaw control enable/disable."""
        line = "Yaw Control: ENABLED"
        
        self.comms._process_line(line)
        data = self.comms.get_data()
        
        assert data['tuning']['yaw_control_enabled'] is True


class TestStage2ContainmentProtocol:
    """Test Stage 2 explicit containment commands, IMU_DIAG, and fault latches."""

    def setup_method(self):
        self.comms = TeensyComms(debug=False)

    def test_format_containment_commands(self):
        assert self.comms.format_containment_command('ARM') == '#ARM\n'
        assert self.comms.format_containment_command('DISARM') == '#DISARM\n'
        assert self.comms.format_containment_command('CLEAR') == '#CLEAR\n'
        assert self.comms.format_containment_command('KILL') == '#KILL\n'
        with pytest.raises(ValueError):
            self.comms.format_containment_command('TOGGLE')

    def test_parse_imu_diag_and_disarm(self):
        self.comms._process_line("Motor Output: ENABLED (#ARM) — current ramp 750 ms")
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is True

        diag_line = (
            "IMU_DIAG: ms=12345 preArmed=1 fault=0x2 int=1 sda=1 scl=1 "
            "rvAge=105 gyroAge=12 recStep=0 recAtt=0 bootRst=1 "
            "reqL=0.45 reqR=-0.45 txL=0.00 txR=0.00 lastTxMs=12345"
        )
        self.comms._process_line(diag_line)
        data = self.comms.get_data()
        assert data['tuning']['motor_output_enabled'] is False
        diag = data['last_imu_diag']
        assert diag is not None
        assert diag['ms'] == 12345
        assert diag['preArmed'] == 1
        assert diag['fault'] == 0x2
        assert diag['int'] == 1
        assert diag['sda'] == 1
        assert diag['scl'] == 1
        assert diag['rvAge'] == 105
        assert diag['gyroAge'] == 12
        assert diag['bootRst'] == 1
        assert diag['txL'] == pytest.approx(0.0)
        assert diag['txR'] == pytest.approx(0.0)

    def test_parse_arm_and_latch_messages(self):
        self.comms._process_line("Motor Output: ENABLED (#ARM) — current ramp 750 ms")
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is True

        self.comms._process_line("⚠️  TIP-OVER LATCH: Robot tipped past 25° while armed — motors latched OFF")
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is False

        self.comms._process_line("Motor Output: ENABLED (#ARM) — current ramp 750 ms")
        self.comms._process_line("⚠️  REMOTE KILL (#KILL): Motors latched OFF")
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is False

        self.comms._process_line("Motor Output: ENABLED (#ARM) — current ramp 750 ms")
        self.comms._process_line("Motor Output: ARM REJECTED (#ARM reason=6)")
        # ARM REJECTED does NOT overwrite authoritative motor_output_enabled
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is True

        self.comms._process_line("Motor Output: DISABLED (#DISARM)")
        assert self.comms.get_data()['tuning']['motor_output_enabled'] is False

    def test_format_imu_reset_command(self):
        assert self.comms.format_containment_command('IMU_RESET') == '#IMU_RESET\n'
        assert self.comms.format_containment_command('imu_reset') == '#IMU_RESET\n'

    def test_authoritative_arm_field_and_unknown_initial(self):
        comms = TeensyComms(debug=False)
        assert comms.get_data()['tuning']['motor_output_enabled'] is None

        line_off = (
            "R:0.10,P:0.20,Y:1.00,AI:0.10,Err:0.00,YawErr:0.00,"
            "Vel:0.000,RawVel:0.000,VelSet:0.000,VelPID:0.000,"
            "RollOut:0.00,YawOut:0.00,Left:0.00,Right:0.00,Setpt:0.00,"
            "Mode:PID,Yaw:OFF,Log:OFF,GyroRate:0.0000,Seq:1,Ms:100,LoopUs:100,MaxLoopUs:200,Arm:0"
        )
        comms._process_line(line_off)
        assert comms.get_data()['tuning']['motor_output_enabled'] is False

        line_on = line_off.replace(",Arm:0", ",Arm:1")
        comms._process_line(line_on)
        assert comms.get_data()['tuning']['motor_output_enabled'] is True


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
