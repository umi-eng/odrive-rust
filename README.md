# ODrive Rust

Rust crates for working with [ODrive](https://odriverobotics.com/) devices.

## Crates

- [`odrive`](odrive/) — A host-side driver for communicating with ODrive devices
  over CAN bus.
- [`cansimple`](cansimple/) — A `no_std` implementation of the CANSimple
  identifier scheme.

## Getting started

Connect to an ODrive on `can0` with node ID `1` and read the bus voltage:

```rust
use odrive::can::ODrive;
use socketcan::tokio::CanSocket;

#[tokio::main]
async fn main() -> std::io::Result<()> {
    let socket = CanSocket::open("can0")?;
    let odrive = ODrive::new(socket, 1);

    let bus = odrive.get_bus_voltage_current().await?;
    println!("Bus voltage is: {}V", bus.voltage());

    Ok(())
}
```

See the crate READMEs and the [`odrive/examples`](odrive/examples/) directory for
more usage examples, including SDO access and applying configuration from a
`flat_endpoints.json` file.

## Development

### Building and testing

```sh
cargo build --workspace --all-features
cargo test --workspace --all-features
```

Hardware-in-the-loop tests in `odrive/tests/hil.rs` require a real ODrive
connected and are ignored by default. See the test file for the required
environment variables and run them with `-- --ignored`.

### Development with devcontainer

```sh
devcontainer up --workspace-folder .
devcontainer exec --workspace-folder . bash
```

## License

This project is licensed under the MPL-2.0 license. See [LICENSE](LICENSE) for
details.
