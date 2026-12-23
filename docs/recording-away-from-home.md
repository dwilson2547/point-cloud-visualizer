# Recording away from home

The rig (Wyse 3040, both VLP-16s and the IMU) records into the Wyse 5070 (`5070n1`) over whatever Wi-Fi
is there. The desktop is not needed. Written 2026-12-20; steps marked ⚠ had not been tried by then.
A real 69 s capture that evening, over the home Wi-Fi with a 12 s dropout in the middle, lost no packets.

**The recording is what counts, not the live map.** The live map can fall behind after 2 to 3 minutes and
skip spins, so **keep the viewer closed while recording** and open it afterwards: with the server at `61f6ee7`
or later, a 262 s walk then stayed under 2 s behind. A Wi-Fi dropout longer than about
10 s leaves gaps in it as well: 467 of 1,369 spins in that capture. The raw recordings on the 5070 were complete each time they were checked, and the
map can be made again from them.

## Before leaving

- [ ] From the laptop, `ssh daniel@5070n1.local` works with the 5070's password.
- [ ] The phone page ("pcv edge") has been opened once at home, which stores an offline copy, and then
      opens again with the phone in airplane mode and Bluetooth on. ⚠
- [x] A one-minute capture with the real lidars arrived complete on the 5070 (2026-12-20,
      `walk-2026-12-20-212141-a` and `-b`, started and stopped from the phone).

## 1. Put the 5070 on the Wi-Fi

1. Plug it into the router with a cable and power it on. The servers answer about 40 s later.
2. From the laptop on the same network: `ssh daniel@5070n1.local`. If the name is not found, use the
   address the router lists for `5070n1`.
3. Names of the networks in range: `sudo iw dev wlp2s0 scan | grep SSID`
4. `sudo nano /etc/netplan/60-wifi.yaml`. Under `access-points:`, copy the two lines of the network already
   there, paste them below it with the same indentation, and change the name and the password in the copy.
   Keep the quotes around both.
5. `sudo netplan try`, then Enter to keep it. Without Enter it goes back to the old settings by itself.
6. `ip -br addr show wlp2s0` shows an address. The cable can come out.

Step 4 was checked with `netplan generate` on a copy of the file; joining a second network is ⚠.

## 2. Put the rig on the same Wi-Fi

On the phone page: connect to `pcv-edge`, scan, pick the network, enter its password ⚠. Then tap
"Find server on this network" and tap the 5070 in the list (it turns blue). Start refuses until that is done.

## 3. Record

Start and Stop on the phone page. A walk becomes two sessions, `walk-<date>-<time>-a` (sensor A with the
IMU) and `-b` (sensor B).

- Look at A on `http://5070n1.local:8080` and B on `http://5070n1.local:8081`.
- **Do not press Stop or Shutdown while the 5070 is out of reach.** The rig then deletes whatever it has
  not sent yet. Go back into range and let it catch up first: after a 12 s dropout it took up to about 27 s
  for data to flow again.
- **After a dropout, stay in range until it has caught up.** If the connection breaks again while the rig is
  still sending what it kept, the recording goes on, but some packets are in it twice and `join-walk` may
  refuse that walk, saying that a lidar restarted. Keep the recording: this can be put right afterwards
  ([issue](issues/2026_12_21_forwarder_exits_when_link_breaks_during_replay.md)).
- The 5070 has to be reachable when a capture starts. After that, the rig holds what it cannot send: in
  memory while the connection survives, as in the 12 s dropout, and on its SSD once the connection is
  reported closed. Longer dropouts are ⚠.

## Check a recording

```bash
ssh daniel@5070n1.local 'ls -lh ~/pcv-recordings/walk-*'
```

Each walk has an `a.raw` and a `b.raw` there ([`recordings.md`](recordings.md)), about 55 MB per minute each. If both
are in `~/pcv-live/8080/log` too, the rig did not find the second server: the recording is still good, but the live map
falls far behind.

If the servers do not answer: `systemctl status pcv-server@8080 pcv-server@8081`, and
`journalctl -u pcv-server@8080 -n 50`.

## Space

356 GB was free on 2026-12-20. Raw data, batch log and map together take roughly 5 MB/s per lidar
(estimate from a 20 s replay), so about 10 hours with both. `~/pcv-data/data.zip` is a spare copy of the older
recordings (31 GB); the unpacked ones are in `~/pcv-data/data`, and the raw ones have their names in `~/pcv-recordings` as well.

## Make the map again from a recording

On the 5070, in `~/workspace/tools/point-cloud-visualizer`, at half speed so the server keeps up ⚠:

```bash
export PATH=~/.nvm/versions/node/v24.24.0/bin:$PATH
npx tsx scripts/replay-raw-capture.ts --session-id walk-<date>-<time>-a \
  --server-url ws://localhost:8080/ws/ingest --speed 0.5
```

It appears as `walk-<date>-<time>-a-replay`. For B use `-b` and port 8081.

## One joined map from both lidars

The two pages show two separate maps while recording; the 5070 does not join them live yet
([built, not installed](dual-vlp16-head.md#the-live-joined-map)). B's has no IMU and can come apart. That does not matter for the recording. The joined map is made afterwards from both recordings, and is
better than either:

```bash
ssh daniel@5070n1.local join-walk        # the newest walk
```

Stop the capture first; it refuses while something is recording. It shows its progress, prints the address of
the map at the end, and finishes by itself if the connection drops. The map appears on port 8080 as
`walk-<date>-<time>-joined`.

| | |
|---|---|
| `join-walk --list` | all walks, and which are joined |
| `join-walk 2217` | the walk with `2217` in its name |
| `join-walk --again` | join the newest walk once more, as `...-joined-2` |
| `join-walk --again --min-range 0.8` | the same, leaving out returns nearer than 0.8 m to either lidar (default 0.5 m). The person carrying the rig shows up 0.54–0.68 m from the lidar in walk `221715` |
| `join-walk --again --voxel-size 0.1` | the same, matching each spin against a 0.1 m map instead of KISS-ICP's default 0.25 m. The stored map stays at 4 cm |
| `join-walk --again --remove-body` | the same, removing the person carrying the rig from every spin before the map is made (about 7 % of points; sized for the Dec 2026 operator, [details](observation-filter.md#the-operator-in-the-map-2026-12-21-walk-walk-2026-12-20-221715-joined)) |

Allow twice the length of the walk. On the 5070 the 262 s walk `walk-2026-12-20-221715` took 7 min 49 s, 1.8 times
its length, with all 2,618 spins joined and at most 1.0 GB of memory in use (measured 2026-12-20). Before spins were
assembled one at a time it took 6 min 30 s and 5.2 GB. Both raw recordings are still read into memory, about
1.9 MB per second of walk; walks longer than that one have not been joined on the 5070 ⚠ unverified.

`rko-walk` makes a second map of the same walk with another odometry, as `...-rko`
([details](rko-lio.md)). It does best when the rig stays parked for the first two seconds of the recording.

A join that was stopped half way leaves an unfinished map in the session list; running `join-walk` again makes a
new one next to it. The command is `scripts/join-walk`, linked into `/usr/local/bin` on the 5070.

## Copy the recordings home

On the machine they should go to, in the clone:

```bash
scripts/recordings pull daniel@5070n1.local
```

They land in `~/pcv-recordings` there, with their checksums compared. The maps are not copied: they can be made again.

## More detail

- [`wyse-5070-server-node.md`](wyse-5070-server-node.md): how the 5070 is set up, updating it, and the
  measurements of how far behind the live map runs.
- [`phone-control.md`](phone-control.md): the phone page, and what Start and Stop do.
- [`wyse-3040-capture-host.md`](wyse-3040-capture-host.md): the rig's computer.
