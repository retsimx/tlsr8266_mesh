# Documentation

### [Firmware](firmware.md)
Comprehensive guide to building custom firmware for TLSR8266 devices, including the unique process of using Rust with LLVM to generate TC32 compatible bytecode. Covers toolchain setup, build process workflow, and LLVM compilation instructions.

### [Products](products.md)
The product-author guide: how to create, build, test, gate and flash a new product on `tlsr8266-platform`. Covers the ownership map, a step-by-step new-product checklist, the boot order, the `Product` trait, the mesh/UART/status/GATT ports, events and OTA, identity, flash and peripheral claims, product interrupts, security, the build/stack/HIL gates and a release checklist, and ends with an API index into the platform rustdoc. Its Rust excerpts are quoted verbatim from the non-shipping `fixture-product` — the compile-tested example, linked by `make fixture` and run on silicon by HIL stage 6 — and from the lamp, and `sdk/tests/test_products_doc.py` checks every excerpt, path, command and API name.

### TC32 LLVM toolchain
The firmware is built by a forked LLVM rather than Telink's proprietary
`tc32-elf-*` tools: `llc` emits TC32 ELF objects directly, `ld.lld --tc32` links
them, and `llvm-objcopy` produces the image. See
[Firmware → LLVM Build Instructions](firmware.md#llvm) for the required tools
(`llc`, `llvm-link`, `opt`, `ld.lld`, `llvm-objcopy`, `llvm-objdump`,
`llvm-nm`), their environment variables, and troubleshooting. The instruction
set and backend reference lives with the fork in
[retsimx/llvm-project](https://github.com/retsimx/llvm-project) at
`llvm/docs/TC32InstructionSet.md`.

### [SWire Interface](swire.md)
Guide to the Rust SWire probe: `probe-pico` firmware for a Raspberry Pi Pico/Pico W and the `probe-tlsr` host CLI. Covers the circuit diagram and pin mapping, boot-time crystal auto-detection, flashing, RTT logs, crash inspection, and ready-to-run stack-watermark and NVM backup/restore recipes.

### [BLE OTA Updater](ble.md)
Complete guide for over-the-air firmware updates via Bluetooth Low Energy. Covers detailed command line arguments, the secure update process workflow, and troubleshooting tips for failed updates.

### [UART Updater](uart.md)
Instructions for updating firmware using the UART interface, which allows remote updates to mesh nodes that aren't within BLE range. Documents the flash_fw_uart.py script parameters and notes that UART updates may take significantly longer for distant mesh nodes.

### [Mesh Adoption](adoption.md)
Detailed process for adding new devices to the mesh network, including mesh address management, security best practices, and step-by-step instructions for using the mesh_add.py script. Covers mesh creation, custom Long-Term Key (LTK) generation, and troubleshooting.

### [Mesh Node Control Utility](mesh_node.md)
Guide to `mesh_node.py` for direct BLE control of individual provisioned mesh nodes without the smart-device-daemon or MQTT broker. Covers authenticated login with existing mesh credentials, light and colour-temperature control, group membership, mesh address and BLE MAC reconfiguration, factory reset, Long-Term Key retrieval, status querying, and AES-CCM notification decryption.

### [Pairing](pairing.md)
Comprehensive documentation on the BLE pairing and security mechanisms for the TLSR8266 mesh system. Covers the pairing state machine, protocol flow, security features, key management, credential verification methods, and includes practical examples for implementation.

### [UART Command Packet Examples](uart_api.md)
Reference documentation with examples of UART command packets for device control (work in progress).

### [BLE & Mesh Hardware/Software Reference](ble_hardware_reference.md)
Comprehensive technical datasheet covering the complete BLE and proprietary mesh implementation. Includes hardware register reference, RF subsystem configuration, interrupt architecture, BLE link-layer state engine, packet formats, GATT attribute table, pairing protocol, OTA update mechanisms, AES cryptography, flash storage layout, and full documentation of the proprietary flooding mesh protocol: access code derivation, mesh/BLE coexistence state machine, packet routing, node status propagation, over-mesh re-pairing, and timing reference.

### TLSR8266 TC32 Instruction Set
Moved to the LLVM fork: `llvm/docs/TC32InstructionSet.md` in
[retsimx/llvm-project](https://github.com/retsimx/llvm-project) (`tc32` branch).
It now documents the backend itself — the ARM Thumb-1 relationship, the
top-nibble permutation, the five TC32 status/IRQ instructions, exact 16/32-bit
patterns, operand domains, and the atomic/wait limitations — rather than the
firmware build.

