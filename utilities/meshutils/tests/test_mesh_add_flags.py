#!/usr/bin/env python3
"""Tests for the mesh_add factory credential flags.

These cover argument parsing only: no BLE connection is opened, ``main()`` is
never awaited, and nothing touches the network. The flags set the factory
defaults used for the initial scan and first authentication, so the literals
below are the contract that keeps existing behaviour unchanged.
"""

import unittest

import mesh_add


class FactoryCredentialFlagTests(unittest.TestCase):
    def test_defaults_are_factory_credentials(self):
        args = mesh_add.build_arg_parser().parse_args(["--mesh_address", "5"])
        self.assertEqual(args.factory_name, "out_of_mesh")
        self.assertEqual(args.factory_password, "123")

    def test_explicit_values_round_trip(self):
        args = mesh_add.build_arg_parser().parse_args(
            [
                "--mesh_address", "5",
                "--factory_name", "bench_factory",
                "--factory_password", "benchpass",
            ]
        )
        self.assertEqual(args.factory_name, "bench_factory")
        self.assertEqual(args.factory_password, "benchpass")


if __name__ == "__main__":
    unittest.main()
