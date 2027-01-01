# Add-ons

Some worlds and models are too large to come with everybody's robosim. They are add-ons: you fetch the ones you want, when you want them.

**In the window**: worlds that are not here yet stand on the start screen in pale colours, with their size. Choose one and press *Download*; when it is there,
the button says *Start*. The button *Add-ons* at the top lists all of them, also those without a world of their own, and deletes them again.

**In a terminal**:

```bash
robosim packs                       # what there is, how large it is, what is here
robosim packs add forest_black_sea  # fetches it, with what it needs
robosim packs remove forest_black_sea
```

An AI agent has the tool `addons` for the same.

| Add-on | What it brings |
|---|---|
| `trees` | 58 kinds of trees and shrubs, young, grown and old, and dead trees, for the library of the editor: [trees.md](trees.md). All forests need it |
| `skies` | 14 more [kinds of clouds](clouds.md), 66 MB. The ten most usual ones come with robosim |
| `fields` | The worlds `farmland` and `harvest`: [a plain of fields](grounds.md) through the year, and machines at work on it |
| `highland`, `badlands`, `limestone` | [One world each](grounds.md): hill country with a village, coloured clay hills, limestone hills |
| `forest_...` | one world each: eight forests of Turkey |

- They lie in `~/.local/share/robosim-packs` (`ROBOSIM_PACKS` names another folder), outside of robosim itself: an update of robosim keeps them.
- A download that breaks off goes on where it stopped, also after the window was closed.
- Every archive must have the checksum that this version of robosim knows. It brings models, worlds and pictures of clouds only, no programs. It comes from the
  [releases on GitHub](https://github.com/mrecepaskar/robosim/releases); nothing is sent there but the request for the file.
- A PC without internet: load the archives (`NAME.tar.zst`) elsewhere, then `robosim packs add NAME --from FOLDER`. `trees` has to be in that folder, too.
- `zstd` has to be installed, as for robosim itself.

## Make one

`config/addons.json` says which models and worlds belong to which add-on; the package leaves them out. `scripts/packs.py` makes the archives and writes their
sizes and checksums to `config/packs.json`, which goes into the package. A release of archives never changes: new ones go to a new release, whose address
stands under `url`, of all or of one add-on. `tests/packs_test.py` tries all of it with a server on this PC.
