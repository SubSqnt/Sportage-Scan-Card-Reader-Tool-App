# Sportage-Scan-Card-Reader-Tool-App

Diagnostics and live-data tool for a 2007 Kia Sportage LX 2.0 (G4GC engine, A4CF1 automatic, K-line, pre-CAN) using a modified ELM327 v1.5 USB adapter (CH340, usually COM3). This repo starts from a working Python command-line scanner; a visual dashboard app is planned on top of it.

A bidirectional scan tool for a 2007 Kia Sportage LX 2.0, using an ELM327 adapter on Windows.

## Status

| Feature | State |
| --- | --- |
| Trouble codes, live data, VIN | Built, tested on the simulator only |
| Standard Mode 08 on-board tests | Built, works only if the ECU reports support |
| Actuator tests (fuel pump, fans, and so on) | Engine built, **no commands for this car yet** |
| Tested on a real vehicle | **Not yet** |

Kia's actuator commands are not public, and this project does not guess them.
Sending guessed control commands to a running vehicle can move real parts.
The list stays empty until commands come from a trustworthy source (see below).

## Dashboard

A live, read-only dashboard in your browser: gauges for engine speed, road speed and coolant, trend tiles for every value the engine computer reports, trouble codes, and a module search.

![Dashboard running on the simulator](docs/dashboard-simulator.jpg)

```bash
python -m kiascan --port COM3 serve
```

```bash
python -m kiascan --sim serve
```

It opens http://127.0.0.1:8765 and listens on this PC only. Switch units between mph/°F and km/h/°C at the top. The dashboard cannot clear codes or run tests; those stay in the command line, where they need typed confirmation.

## Setup

```bash
pip install -r requirements.txt
```

Try it without a car:

```bash
python -m kiascan --sim info
```

```bash
python -m kiascan --sim actuate sim_fuel_pump --seconds 2
```

## First run on your adapter

Pair the adapter, then find its port:

```bash
python -m kiascan ports
```

Check what the adapter can do. This needs no car:

```bash
python -m kiascan --port COM3 probe
```

If it replies with garbage or times out, try `--baud 115200` or `--baud 9600`.
If your modified adapter has a switch, try each position, since K-line and CAN may be selected there.

Then plug in, turn the ignition on with the engine off, and run:

```bash
python -m kiascan --port COM3 --log session.log info
```

```bash
python -m kiascan --port COM3 dtc
```

If auto-detect fails, force the protocol with `--protocol 5`, `--protocol 4` or `--protocol 3`.

## Commands

| Command | What it does | Changes the car? |
| --- | --- | --- |
| `ports` | List COM ports | No |
| `probe` | Test adapter features | No |
| `info` | Protocol, VIN, supported data | No |
| `live` | Live engine data | No |
| `dtc [--module NAME]` | Read trouble codes | No |
| `clear [--module NAME]` | Clear codes and readiness monitors | Yes |
| `tests` | List Mode 08 tests | No |
| `run-test ID` | Run a Mode 08 test | Yes |
| `actuators` | List profile tests | No |
| `actuate ID` | Run a profile test | Yes |
| `discover --addr 01-FF` | Search for modules, read-only | No |
| `raw HEX [--addr XX]` | Send one read-only request | No |

## Safety limits

- Actuator tests are blocked unless the engine ECU confirms engine speed and road speed. If it can't, the test does not run.
- By default a test needs the engine off and the vehicle stopped.
- You must type `RUN` before a test starts.
- Tests last 30 seconds at most, and each can set a lower limit.
- The stop command is sent after every test, including after Ctrl+C or a lost connection, with up to 3 attempts. If none is acknowledged, you are told to turn the ignition off.
- Profiles may only use control services 30, 31 and 32. Reflash, ECU reset, security access and memory-write services are rejected.
- Airbag modules cannot be actuated.
- `raw` and `discover` only send read-only requests.

Interlocks check engine data only while the test targets the engine ECU. Tests on other modules are checked once, before starting.

## Adding actuator tests

Add entries to `profiles/sportage_2007_2.0.json`. Good sources, best first:

1. Traffic captured from a professional tool (GDS, Hi-Scan, or an aftermarket bidirectional scanner) on this car or an identical one.
2. A factory service manual for the procedure and conditions, combined with a capture for the bytes.

```json
{
  "id": "example",
  "name": "What this output is",
  "module": "engine",
  "start": "hex bytes from your capture",
  "stop": "hex bytes from your capture",
  "max_seconds": 3,
  "verified": false,
  "warning": "Anything to watch for"
}
```

Leave `verified` false until you have watched the test work. It then needs `--allow-unverified`.

Use `discover` to confirm module addresses. The engine address in the profile, `10`, is the common convention and is not yet confirmed on this car.

## Tests

```bash
python -m unittest discover -s tests -t .
```
