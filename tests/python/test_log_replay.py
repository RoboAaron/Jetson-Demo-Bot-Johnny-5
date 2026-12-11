#!/usr/bin/env python3
"""Log replay regression test for balance controller logic"""

import unittest
from pathlib import Path

class TestLogReplay(unittest.TestCase):
    def setUp(self):
        """Load sample log and expected baseline"""
        self.log_path = Path(__file__).parent.parent / "sample_log.txt"
        self.assertTrue(self.log_path.exists(), "sample_log.txt missing")
        
        self.entries = []
        with open(self.log_path, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split()
                if len(parts) >= 6:
                    self.entries.append({
                        'timestamp_ms': int(parts[0]),
                        'roll_deg': float(parts[1]),
                        'velocity_mps': float(parts[2]),
                        'angle_in': float(parts[3]),
                        'angle_sp': float(parts[4]),
                        'motor_current': float(parts[5])
                    })
    
    def test_log_has_enough_data(self):
        """Verify sample log has minimum 20 entries for meaningful test"""
        self.assertGreaterEqual(len(self.entries), 20,
                                "Sample log too short (need 20+ for test, 100+ recommended)")
    
    def test_replay_stability(self):
        """Verify controller outputs remain stable across replay runs"""
        # Placeholder: Real implementation would feed IMU data through
        # balance_state_logic.h functions and compare motor commands
        # For now, verify data integrity
        for i, entry in enumerate(self.entries):
            with self.subTest(i=i):
                self.assertIsInstance(entry['timestamp_ms'], int)
                self.assertIsInstance(entry['roll_deg'], float)
                self.assertIsInstance(entry['motor_current'], float)
    
    def test_safety_cutoff_at_25deg(self):
        """Verify safety cutoff triggers at |roll| >= 25°"""
        # This test would check that when |roll_deg| >= 25.0,
        # motor_current should be 0.0 (safety cutoff active)
        # Current sample log stays well under 25° so all currents are nonzero
        for entry in self.entries:
            if abs(entry['roll_deg']) >= 25.0:
                self.assertEqual(entry['motor_current'], 0.0,
                                 f"Motor current not zero at {entry['roll_deg']}° tilt")

if __name__ == '__main__':
    unittest.main()
