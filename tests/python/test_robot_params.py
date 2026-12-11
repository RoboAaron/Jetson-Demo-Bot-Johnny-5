#!/usr/bin/env python3
"""Tests for robot_params_loader.py"""

import unittest
from robot_params_loader import load_robot_params, get_value, get_robot_params_path

class TestRobotParams(unittest.TestCase):
    def test_params_file_exists(self):
        """Verify robot_params.yaml exists"""
        self.assertTrue(get_robot_params_path().exists())
    
    def test_load_params(self):
        """Verify parameters load without error"""
        params = load_robot_params()
        self.assertIsNotNone(params)
        self.assertIn('johnny5', params)
    
    def test_get_wheel_radius(self):
        """Verify wheel_radius is documented"""
        params = load_robot_params()
        value = get_value(params, 'wheel_radius')
        self.assertIsNotNone(value)
        self.assertGreater(value, 0.0)
    
    def test_get_missing_key(self):
        """Verify get_value returns default for missing keys"""
        params = load_robot_params()
        value = get_value(params, 'nonexistent_key', 42.0)
        self.assertEqual(value, 42.0)

if __name__ == '__main__':
    unittest.main()
