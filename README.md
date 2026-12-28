# ER-Force Framework
This is the framework of the SSL-Team ER-Force. Its main features are:
- Simulating SSL games with a varying number of robots on different possible field sizes
- Control robots, either autonomously using a Typescript/Lua AI script or manually
- Create recordings of the game and play them back

Note, that development of the **ER-Force autoref** does not happen in this
repository - there is a separated repository [found
here](https://github.com/robotics-erlangen/autoref). However, to ease the
development of our AI scripts, it is contained as a `git` Submodule here. To
use it, clone the repository using the `--recurse-submodules` flag. If you
already cloned it, you can also use `git submodule init && git submodule update
--recursive`.

Ra for Windows is built in a nightly pipeline and can be [downloaded here](https://project.robotics-erlangen.de/robocup/software/-/jobs/artifacts/master/download?job=cross-compile-ra).

## Getting started and compiling the framework
First, [see here](COMPILE.md) on how to setup a build environment.

You may then compile the [various
programs](#contained-programs-and-their-corresponding-makefile-target)
contained in the framework, or all of them using `make all`.

**Note for Robocup 2021 participants**
If you just intend to use the simulator to connect with your own software over
the network, you only need to build the [Simulator CLI](#simulator-cli).

## Contained programs (and their corresponding Makefile Target)

### Ra and Horus
Target: `ra`

The main program we use for development. Offers a GUI the various features
provided by the framework.
- Simulating a SSL game
- Control robots either manually or autonomously using a Typescript/Lua AI script
- Send commands to real robots using a wireless transceiver
- Create recordings of the game and play them back (using the Logplayer Horus)

...and many more. For a more complete description, [see here](docs/ra.md).

### Simulator CLI
Target: `simulator-cli`

Simulate the physics of a SSL game. The program will receive a team's robot
commands encoded using the [SSL simulation
protocol](https://github.com/RoboCup-SSL/ssl-simulation-protocol) and broadcast
the state of the world (i.e. positions of robots and the ball) using the SSL
vision protocol.
The `simulator-cli` multicasts the vision packets on **port 10020** (instead of the usual 10006) to avoid conflicts in tournament networks.

The `simulator-cli` takes three command line arguments:
- `-g short_file_name` sets the initial geometry to one of the defaults in `config/simulator`.
- `--realism short_file_name` sets the initial realism to on of the defaults in `config/simulator-realism`
- `--localhost` forces the simulator to use the localhost as the multicast address (and thus only send packets to the local machine).

A `short_file_name` is just the filename without the path or the extension.
For example, to start the binary with no realism and 2018 setup, call `simulator-cli -g 2018 --realism None`

#### Robot-side position control (ibis)

The ibis command receiver emulates the robot's STM32 (G474) main board: it
accepts `POLAR_VELOCITY_TARGET` (control mode 3) only and does **not** close a
position loop. In the robot-side position control setup, `crane` sends
`POSITION_TARGET` (mode 4) commands that are consumed by the CM4 position
controller (`cm4_sim`) running between `crane` and the simulator:

```text
crane --mode 4--> cm4_sim --mode 3--> simulator-cli
                     ^                     |
                     +--- ibis feedback ---+
```

A mode 4 command arriving directly at the simulator means `cm4_sim` is missing
from the chain; the simulator stops that robot and logs why instead of
misreading the mode arguments. See
[docs/robot-side-position-control.md](docs/robot-side-position-control.md) for
the packet contract and port assignment.

#### Two ibis teams in one simulator

By default the ibis protocol serves one team. To let two ibis teams play each
other, give the other team its own ports:

```text
simulator-cli --ibis-use-referee --ibis-port 12346 \
    --ibis-opponent-port 13346 --ibis-opponent-feedback-port-base 51100
```

The opponent always gets the colour the first team does not have, and uses the
same robot model, limits and feedback format. Both options are required
together. Each team needs its own `cm4_sim` listening on its feedback ports.

### Other utilities
This repo also contains various utilities:
- `amun-cli` - run an AI script from the command line.
- `loganalyzer` - analayze the memory usage of a log file.
- `logcutter-cli` - merge together multiple logs and remove unwanted sections.
- `replay-cli` - replay a log with an AI script. Can also be used for profiling.
- `visionanalyzer` - convert a SSL vision log to our own format and run the autoref on it.
- `visionextractor` - extract a SSL vision log from our own log format.

These executables are found alongside the Ra executable. Run them with `-h` for further usage information.

## Language services and Tests
A guide for setting up linting services and editor integration is provided at
[docs/language-services.md](docs/language-services.md). This is mostly for
internal usage but may be interesting if you wish to contribute.
