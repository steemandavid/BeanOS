Skybean takes to the skies! 🚀

A miniature ESP32-based DIY rocket flightcomputer and data logger.

## Documentation

- [Project Setup](docs/SETUP.md)
- [Architectural Design](docs/ARCHITECTURE.md)
- [Style Guide](docs/STYLEGUIDE.md)
- [Web API and flight files](components/bean_webui/api.md)
- [PC tests](tests/host/README.md)
- [V1 bench test results](docs/TESTS_V1.md)
- [V2 test results](docs/TESTS_V2.md)
- [V4 bench test results](docs/TESTS_V4.md)
- [V5 test results](docs/TESTS_V5.md)
- [V6 test results (telemetry)](docs/TESTS_V6.md)
- [V7 test results (updates)](docs/TESTS_V7.md)
- [Telemetry dongle](dongle/README.md)

See the linked documents above for setup instructions, architecture, and coding standards.

To convert flights from the USB stick to CSV: `python3 tools/flightlog.py flight_001.bin`
