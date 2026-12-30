# nwaim

An auto-aiming client for [NewtonWars](https://github.com/Draradech/NewtonWars),
the game in which players shoot each other with missiles that are bent by the
gravity of planets. nwaim connects to a server as a bot, works out where to
shoot, and learns how its opponents behave.

## Build

    make

You need Linux, a C compiler (the Makefile's flags are meant for GCC or Clang)
and the maths library. Xlib is optional: it is found with `pkg-config`, and only
the live view needs it.

## Run

    ./nwaim [-w] <hostname> <port> <player name>

The server's default port is 3490. Player names are printable ASCII, and the
server cuts them to 15 characters.

With `-w`, a window shows the battlefield live: players, planets (as sent or as
worked out) and missiles. Closing the window does not stop the client.

The binary is built with `-march=native`, so build it on the machine that runs
it, or set your own `CFLAGS`.

## What it does

### Aiming

Each time an opponent appears at a new position, nwaim searches for a trajectory
that hits it, simulating the missile with the same physics as the server. It
fires one accurate shot per position. It replaces that shot only if the server
deletes it in mid-flight, which happens because the server keeps a limited number
of missiles per player and the debris of a killed player takes some of them.

Among the possible shots it prefers the one that hits soonest, counting the wait
for enough energy. Angles are sent with only as many decimals as needed to hit,
and the velocity only when it changes, because the server limits the traffic a
client may send.

### Unknown planets

By default, a server does not tell bots where the planets are. nwaim then works
the map out from the paths of all finished missiles (`mapfit.c`), in background
processes, up to four of them. Until the map is good enough, it fires *ranging
shots*: best guesses whose paths improve the map. If the server does send the
planets (`sendplanets 1`), no ranging is needed.

### Learning

Players only move when they are killed, so a shot is wasted if somebody else is
faster. nwaim learns (`learn.c`)

- for every opponent, how likely they are to be killed, depending on how long
  ago they appeared,
- how long it survives itself, and how often its long shots get lost,
- which targets are worth more: the leader of the round counts twice, and a
  victim's energy is shared with its killer.

It uses this to choose which target to shoot at, and how. Old observations fade,
so it follows players who change their ways. Nothing is saved: the bot protocol
sends no names, and learning starts afresh with every run.

## Output

nwaim logs one line per event: positions, shots and their fate, with a running
total such as

    [accurate shots: 12 hit, 3 too late, 0 missed; ranging shots: 5, 1 hit]

*Too late* means somebody else got the target first. Every 30 seconds, lines
starting with `learned:` summarise what it knows about each player.

## Source

| File | Content |
|---|---|
| `nwaim.c` | protocol, aiming, firing |
| `flymany.h` | simulation of many missiles at once |
| `learn.c`, `learn.h` | model of the opponents, value of a shot |
| `mapfit.c`, `mapfit.h` | reconstruction of the planets |
| `view.c`, `view.h` | live view (X11) |

nwaim assumes the server's default settings for energy (2 per second, at most
200), for missiles per player (16, raised if it sees that there are more) and for
the size of the battlefield.

## Experiments

The branch `energy-spending` is **not** part of `main`:

- *Hold fire* unless a shot is worth its energy. It won more kills on a local
  test bench, but did far worse against the opponents on a live server.
- *Shooting itself* to deny an attacker the kill, or to start again with fresh
  energy, against at most three opponents. Promising on the test bench, not yet
  shown to help in live play.
