# Licences: what may be given to whom

Notes of engineers, not legal advice. They follow Epic's Unreal Engine licence **"Last updated: December 10, 2026"**
(`LICENSE.md` in Epic's repository on GitHub, for licensed users; it holds for 5.9). Section numbers are those of that text.
Read it again when the engine is updated: this version changed much, and
[Epic lists the changes](https://www.unrealengine.com/eula-change-log/unreal).

## Unreal Engine

| Question | Licence | For robosim |
|---|---|---|
| May we give away or sell the packaged program? | §4: yes, object code as a part of a product, when our users get a licence that disclaims everything on Epic's behalf | `packaging/LICENSE.txt` is a draft of it; a lawyer has to read it |
| Under which licence is our own code? | §2: only Epic's technology is under Epic's licence, the rest is ours to license as we like | Open: a decision of the owner, see below |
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

## Worlds and models

| What | Licence | Duty |
|---|---|---|
| Textures, plants, objects of Poly Haven | CC0 | none |
| Alpine valley: heights and pictures of swisstopo | free use, also commercial | name the source: "Source: Federal Office of Topography swisstopo" |
| PX4, its models and airframes | BSD-3-Clause | keep the licence text (`licenses/`) |

## Licence of our own code: the choices

| Choice | Good for | Bad for |
|---|---|---|
| **Open core** (Apache-2.0 for core, API, ROS bridge and file formats; the Unreal side and the package free of charge but closed) | trust and contributions of robotics people, who are used to Apache (Gazebo, ROS 2); something remains to sell | two licences to explain |
| All open (Apache-2.0) | the fastest spread | anybody may sell it |
| All closed, free download | keeps everything open for later | few researchers build on what they cannot read |

Our suggestion is the open core. It can wait until the first release, but not longer: what was given out once under
Apache-2.0 stays so. GPL is not possible for anything that is linked with Unreal.

## Name

"RoboSim" is already the name of several robot simulators (a NASA/Vanderbilt one of the 1980s, one of NASA's Robonaut, teaching
tools of universities and others). It can hardly be protected or found on the web. Choose another name before the first
release, and have the trademark registers searched (TÜRKPATENT, EUIPO, USPTO, WIPO). It must not contain "Unreal", "Gazebo", "PX4" or "ROS".

## Before a release

`scripts/release_check.sh` looks at what a program can look at. People have to do the rest:

1. Decide the name and the licence of our code; fill in the brackets of `packaging/LICENSE.txt` and have a lawyer read it.
2. Put the downloaded library sources beside the package.
3. When money is earned: Epic's Release Form.
4. Read Epic's licence again if it is newer than the date above.
