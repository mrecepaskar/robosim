# Licences: what may be given to whom

Notes of engineers, not legal advice. They follow Epic's Unreal Engine licence **"Last updated: December 10, 2026"**
(`LICENSE.md` in Epic's repository on GitHub, for licensed users; it holds for 5.9). Section numbers are those of that text.
Read it again when the engine is updated: this version changed much, and
[Epic lists the changes](https://www.unrealengine.com/eula-change-log/unreal).

## Unreal Engine

| Question | Licence | For robosim |
|---|---|---|
| May we give away or sell the packaged program? | §4: yes, object code as a part of a product, when our users get a licence that disclaims everything on Epic's behalf | `packaging/LICENSE.txt` |
| Under which licence is our own code? | §2: only Epic's technology is under Epic's licence, the rest is ours to license as we like | Apache-2.0, see below |
| Are we an "Engine Product"? | §7: yes as soon as anything from Unreal's `Developer` or `Editor` folders is inside, also as object code, or when users can build their own products with the engine. Then "fork of Unreal Engine that is independently maintained" must stand in the program, the readme and every page about it, and Epic gets a Release Form first | No. Our world editor is our own code in a run-time module. The package is a `Shipping` build with all engine plugins off: 158 engine modules, none of these folders. `scripts/unreal_parts.py` checks that at every build. The former `Development` package was one |
| May the package contain GPL code? | §6: nothing that would put Epic's technology under other terms | None, see below |
| What does it cost? | §17, §21, §22: nothing without direct revenue; 5 % of what a product earned above its first 1,000,000 USD, quarters below 10,000 USD left out | Nothing for now. From the first sale on, keep books per product |
| When does Epic have to be told? | §20: a Release Form before a product that earns money is given out, and before any Engine Product. §23: a report within 45 days after a quarter with royalties | Not for a free release. Before the first paid one: yes |
| Seats? | §19: from 10,000,000 USD of yearly revenue of the whole group; money raised from investors counts | Nobody now. Those who build robosim from source accept Epic's licence themselves |
| May our source be public? | §3: yes, even engine source may go out with the licence text | The repository holds only our code; users get the engine from Epic |
| What has to be written? | §9: two sentences of credits; the licences of the third-party parts in the engine; the trademark rules of brand.epicgames.com | `packaging/NOTICE.txt`; `licenses/unreal/` in the package, written by `scripts/unreal_parts.py` |
| Export | §15: export control and sanctions of the USA | In the users' licence |

We found no ban on military use, safety-critical use, or training of AI models with the pictures. Ask Epic in writing before a
business depends on one of these. The licence is under the law of New York, with arbitration and a waiver
of class actions (§13, §14; objection by letter within 30 days after accepting).

## Libraries

`packaging/licenses.txt` names the licence of every library in the package, and `scripts/package.sh` stops at a library
that is not listed. Ubuntu's GDAL and libtiff bring GPL libraries along (Poppler, the MySQL client, rttopo, JBIG-KIT),
so `scripts/build_libraries.sh` builds both without them. Its height maps are the same to the last digit.

The LGPL, MPL and FreeImage libraries, and GCC's run-time libraries (GPL with an exception), are separate files in `lib/`, which a
user can replace. Their source has to be offered: the package's `SOURCES.txt` names the exact Ubuntu source package and link of each
(`scripts/library_sources.sh`; `--check` tries the links, `--download` fetches the sources). A release should carry the
downloaded sources beside it, because we cannot promise that Ubuntu keeps every version.

### Video

OpenH264 (BSD-2-Clause), Kvazaar (BSD-3-Clause) and FFmpeg's libraries (LGPL, built without its GPL parts; x264 and x265 are not inside) are free software, but H.264
and H.265 are also covered by patents, which a licence for the code does not settle. Cisco pays for H.264 only when its own finished file of OpenH264 is downloaded
from Cisco; ours is built from source. That is usual for free software and research. Whoever sells a product with it should ask
Via LA (H.264) and Access Advance or Via LA (H.265), or leave the encoders out: Motion JPEG, raw video and FFV1 do without them.

## Worlds and models

| What | Licence | Duty |
|---|---|---|
| Textures, plants, objects of Poly Haven | CC0 | none |
| Leaves of [ambientCG](https://ambientcg.com) | CC0 | none |
| Vehicles `assets/models/car_*`, also in the city: Daniel Zhabotinsky, ministephen (Sketchfab) | CC BY 4.0 | name authors and links, as in NOTICE and in every `model.config` |
| Tractors `assets/models/tractor*`: le0tard (Sketchfab) | CC BY 4.0 | the same |
| Alpine valley: heights and pictures of swisstopo | free use, also commercial | name the source: "Source: Federal Office of Topography swisstopo" |
| Canyon: heights of the USGS (3DEP), pictures of the USDA (NAIP) | public domain | nothing; we name them in the models |
| Mountain lake: heights and pictures of swisstopo | free use, also commercial | name the source: "Source: Federal Office of Topography swisstopo" |
| Mountain lake, hills beyond the border: Copernicus WorldDEM-30 | free use, also commercial | the sentence in the credit of `lake_beyond` |
| Climates `api/climates.json`: ERA5 of the Copernicus Climate Change Service, through open-meteo.com | CC BY 4.0 | name them, as in the file, [clouds.md](clouds.md) and NOTICE |
| Measured winds: Alexa and Wildmann, TEAMx-PC22 (Zenodo); a public log of PX4 Flight Review | CC BY 4.0 | name them, as in `wind/*.csv`, [wind.md](wind.md) and NOTICE |
| Systems of Gazebo Jetty (`third_party/gz-sim-jetty`), and what was made after Gazebo's magnetometer | Apache-2.0 | keep the notices; changed places are marked |
| Gazebo's message library, with a patch (`third_party/gz-transport`) | Apache-2.0 | keep the notices; its README names the changes |
| MuJoCo, and Gazebo's plugin for it (`third_party/gz-physics-mujoco`) | Apache-2.0; MuJoCo's own parts have licences of their own, all permissive | `licenses/mujoco` in the package holds its licence and `THIRD_PARTY_NOTICES`; changed places are listed in the plugin's README |
| [Jolt Physics](https://github.com/jrouwe/JoltPhysics); its plugin for Gazebo, `src/jolt`, is our own | MIT | `licenses/jolt` |
| PX4, its models and airframes | BSD-3-Clause | keep the licence text (`licenses/`) |

## Licence of our own code: Apache-2.0

Everything in the repository, the Unreal side included, is under the Apache License 2.0 (`LICENSE`). The aim is that as many people
as possible use and improve it, and that its author becomes known:

- it is the licence of Gazebo and ROS 2, so companies and universities know it and need not ask their lawyers;
- anybody may use, change and sell it, but has to keep the copyright line and what stands in `NOTICE`;
- it gives a patent licence, which MIT and BSD do not say anything about;
- it goes together with Epic's licence. GPL would not: §6 forbids it.

Contributions come under the same licence, by section 5 of its text. The *name* stays with the author: section 6 gives no right to it.
What was given out under it stays so; later versions could be licensed otherwise only for code that is our own.

The package (`packaging/LICENSE.txt`) is the same, and adds the words that Epic wants for its part (§4). It is written by engineers on the
model of Epic's text; no lawyer has read it. The risk is small as long as robosim is free of charge. Before it is sold, or before a
customer signs a contract about it, a lawyer should read it.

## Name

"RoboSim" is already the name of several robot simulators (a NASA/Vanderbilt one of the 1980s, one of NASA's Robonaut, teaching
tools of universities and others). It can hardly be protected or found on the web. Choose another name before the first
release, and have the trademark registers searched (TÜRKPATENT, EUIPO, USPTO, WIPO). It must not contain "Unreal", "Gazebo", "PX4" or "ROS".

## Before a release

`scripts/release_check.sh` looks at what a program can look at. People have to do the rest:

1. Decide the name.
2. Put the downloaded library sources beside the package.
3. When money is earned: Epic's Release Form.
4. Read Epic's licence again if it is newer than the date above.
