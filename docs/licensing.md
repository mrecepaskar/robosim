# Licences: what may be given to whom

Notes of engineers, not legal advice. **Before the first release somebody has to read the Unreal licence
that was accepted when the engine was downloaded**, on <https://www.unrealengine.com/eula/unreal>. That page
refuses automated reading, so what follows quotes Epic's combined licence in a PDF of June 2022, and Epic's
web pages for the prices since 2024.

## Unreal Engine

| Question | Licence text | For robosim |
|---|---|---|
| May we give away or sell the packaged program? | 3: yes, with the engine "only in object code and only as an inseparable part of the Product" | Yes. The package holds a cooked Unreal program |
| With our world editor? | 3(a) and 4(a): "Engine Tools", which are Unreal's editor and all code in its `Developer` and `Editor` folders, go only to other licensees, through Epic's channels | Our editor is our own code in a run-time module and uses no editor module of Unreal. **To check:** the package is a `Development` build; a release should be a `Shipping` build, and its list of modules looked through |
| May the package contain GPL code? | 5(a): nothing under GPL, and LGPL only when "merely dynamically linking a shared library". CC BY-SA content is named too | Done, see below |
| What does it cost? | 3(b): nothing until a product directly earned 1,000,000 USD; royalty after that. [Epic's pages](https://www.unrealengine.com/en-US/license) say 5 % of what is above | Nothing for now |
| Do we or our users need paid seats? | Epic's pages: 1,850 USD a year per seat, for companies above 1,000,000 USD of yearly revenue that do not make games. A product given to third parties that runs engine code pays royalties instead | Users of the package need no seat. Those who build it from source accept Epic's licence themselves |
| May the source be public? | 4(a): no engine code beyond snippets of 30 lines | Yes: the repository holds our code only. Users get the engine from Epic |
| What has to be written? | 3(c): a licence for our users that disclaims all warranties for Epic's part. 6(a): two sentences in the credits | `packaging/NOTICE.txt` has the credits. **Missing:** the licence for our users |

Not found in that text, so to be looked for in the current one: rules for military or safety-critical use, and for
training of AI. When Epic has to be told about a product, and about its revenue, is in the Royalty Addendum.

## Libraries

`packaging/licenses.txt` names the licence of every library in the package, and `scripts/package.sh` stops at a library
that is not listed. Ubuntu's GDAL and libtiff bring GPL libraries along (Poppler, the MySQL client, rttopo, JBIG-KIT),
so `scripts/build_libraries.sh` builds both without them. Its height maps are the same to the last digit.
The LGPL libraries are separate files in `lib/`, which a user can replace. Whoever hands out the package must also offer
their source: a link to the exact Ubuntu source packages. **Missing:** that list.

## Worlds and models

| What | Licence | Duty |
|---|---|---|
| Textures, plants, objects of Poly Haven | CC0 | none |
| Alpine valley: heights and pictures of swisstopo | free use, also commercial | name the source: "Source: Federal Office of Topography swisstopo" |
| PX4, its models and airframes | BSD-3-Clause | keep the licence text (`licenses/`) |

## Before a release

1. Read the current Unreal licence; ask Epic about anything unclear.
2. A `Shipping` build, and a look at its modules.
3. A licence for robosim itself and one for the users of the package.
4. The list of source packages for the LGPL libraries.
5. The final name, without "Unreal" in it.
