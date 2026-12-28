# Walksnail Avatar (`walksnail`)

A [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod for the **DJI Goggles 3 (`zv902`, firmware
`01.00.1600`)**: the shell of a receiver for Walksnail Avatar video. Made from
[tinkerglass-mod-fpvos](https://github.com/bkleiner/tinkerglass-mod-fpvos) by Benedikt Kleiner.

> [!WARNING]
> **It shows no live video.** It has not been run on goggles, and its Avatar receiver is too slow for their CPU. What it is for now is recording
> samples ([docs/link.md](docs/link.md)).
> It has nothing to transmit with. Installs on a Goggles 3 are permanent: read
> [docs/architecture.md](docs/architecture.md) first.

## Building and testing

Node 24, `pnpm`, a C compiler, python3, Android NDK r27c.

```sh
sh test/host-tests.sh                 # needs a tinkerglass checkout at ./tinkerglass
cd /path/to/tinkerglass
./tg dev pack --dir=/path/to/g3-walksnail
```

## License

AGPL-3.0-or-later; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
Not affiliated with, authorized, or endorsed by DJI, Walksnail, Caddx, or Artosyn.
