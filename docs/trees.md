# Trees and forests

58 species that grow in Turkey, each at any age, height and time of the year, and forests of them. They are not scans: every tree grows by
the habit of its species, every leaf is drawn after its botanical shape. Another seed is another tree.

Sixteen of them come with robosim. The others and the forests are [add-ons](addons.md): `robosim packs add trees`, `robosim packs add forest_black_sea`.

## A tree

```xml
<include><uri>model://tree_oriental_beech</uri><pose>10 5 0 0 0 0</pose></include>
```

`tree_NAME` stands grown in the open, `tree_NAME_young` has about a fifth of these years and `tree_NAME_old` twice as many. Any other one is made with

```
cd scripts/assets
./trees.py cedar --age 400                          # tree_cedar_400
./trees.py turkey_oak --age 60 --height 14 --crowd 1 --seed 7 --name slim_oak
```

`--crowd` says how close the neighbours stand: in a dense forest (1) a tree is high, with a small crown on a bare trunk; in the open (0) it is broad
and has branches nearly to the ground.

| Name | Turkish | Latin | Grown | Leaves open | Leaves fall | Blossoms |
|---|---|---|---|---|---|---|
| `turkish_pine` | Kızılçam | *Pinus brutia* | 22 m, 70 years | evergreen |  |  |
| `black_pine` | Karaçam | *Pinus nigra pallasiana* | 26 m, 110 years | evergreen |  |  |
| `scots_pine` | Sarıçam | *Pinus sylvestris* | 26 m, 100 years | evergreen |  |  |
| `stone_pine` | Fıstık çamı | *Pinus pinea* | 17 m, 80 years | evergreen |  |  |
| `aleppo_pine` | Halep çamı | *Pinus halepensis* | 17 m, 60 years | evergreen |  |  |
| `oriental_spruce` | Doğu ladini | *Picea orientalis* | 32 m, 110 years | evergreen |  |  |
| `nordmann_fir` | Uludağ göknarı | *Abies nordmanniana* | 32 m, 120 years | evergreen |  |  |
| `taurus_fir` | Toros göknarı | *Abies cilicica* | 25 m, 110 years | evergreen |  |  |
| `cedar` | Toros sediri | *Cedrus libani* | 24 m, 150 years | evergreen |  |  |
| `cypress` | Servi | *Cupressus sempervirens* | 20 m, 70 years | evergreen |  |  |
| `arizona_cypress` | Mavi servi | *Cupressus arizonica* | 14 m, 40 years | evergreen |  |  |
| `greek_juniper` | Boylu ardıç | *Juniperus excelsa* | 12 m, 200 years | evergreen |  |  |
| `yew` | Porsuk | *Taxus baccata* | 11 m, 150 years | evergreen |  |  |
| `oriental_beech` | Doğu kayını | *Fagus orientalis* | 30 m, 120 years | April | October to November |  |
| `pedunculate_oak` | Saplı meşe | *Quercus robur* | 25 m, 160 years | April to May | October to December |  |
| `turkey_oak` | Saçlı meşe | *Quercus cerris* | 24 m, 130 years | April to May | November to December |  |
| `sessile_oak` | Sapsız meşe | *Quercus petraea* | 24 m, 150 years | April to May | October to December |  |
| `holm_oak` | Pırnal meşesi | *Quercus ilex* | 14 m, 100 years | evergreen |  |  |
| `kermes_oak` | Kermes meşesi | *Quercus coccifera* | 5 m, 60 years | evergreen |  |  |
| `hornbeam` | Gürgen | *Carpinus betulus* | 20 m, 90 years | April | October to November |  |
| `sweet_chestnut` | Anadolu kestanesi | *Castanea sativa* | 26 m, 130 years | April to May | October to November | June to July |
| `silver_linden` | Gümüşi ıhlamur | *Tilia tomentosa* | 23 m, 90 years | April | October to November | May to June |
| `ash` | Dişbudak | *Fraxinus angustifolia* | 26 m, 90 years | April to May | September to October |  |
| `alder` | Kızılağaç | *Alnus glutinosa* | 21 m, 60 years | April | October to December |  |
| `elm` | Ova karaağacı | *Ulmus minor* | 24 m, 90 years | April | October to November |  |
| `sycamore_maple` | Dağ akçaağacı | *Acer pseudoplatanus* | 25 m, 100 years | April | October to November |  |
| `norway_maple` | Çınar yapraklı akçaağaç | *Acer platanoides* | 20 m, 80 years | April | October to November |  |
| `field_maple` | Ova akçaağacı | *Acer campestre* | 13 m, 70 years | April | October to November |  |
| `aspen` | Titrek kavak | *Populus tremula* | 20 m, 45 years | March to April | October to November |  |
| `birch` | Huş | *Betula pendula* | 20 m, 55 years | April | October to November |  |
| `rowan` | Kuş üvezi | *Sorbus aucuparia* | 11 m, 50 years | April | October to November | May |
| `sweetgum` | Anadolu sığla ağacı | *Liquidambar orientalis* | 20 m, 90 years | April | November to December |  |
| `oriental_plane` | Doğu çınarı | *Platanus orientalis* | 30 m, 150 years | April to May | October to December |  |
| `white_willow` | Ak söğüt | *Salix alba* | 20 m, 50 years | March to April | November to December |  |
| `weeping_willow` | Salkım söğüt | *Salix babylonica* | 13 m, 35 years | March | November to December |  |
| `lombardy_poplar` | Servi kavağı | *Populus nigra italica* | 26 m, 35 years | March to April | October to November |  |
| `white_poplar` | Ak kavak | *Populus alba* | 24 m, 50 years | March to April | October to November |  |
| `horse_chestnut` | At kestanesi | *Aesculus hippocastanum* | 22 m, 80 years | March to April | September to November | April to May |
| `black_locust` | Yalancı akasya | *Robinia pseudoacacia* | 20 m, 50 years | April to May | October to November | May |
| `tree_of_heaven` | Kokarağaç | *Ailanthus altissima* | 20 m, 45 years | April to May | October to November |  |
| `mulberry` | Dut | *Morus alba* | 11 m, 50 years | April | October to November |  |
| `nettle_tree` | Çitlembik | *Celtis australis* | 19 m, 90 years | April to May | October to November |  |
| `eucalyptus` | Okaliptüs | *Eucalyptus camaldulensis* | 30 m, 40 years | evergreen |  |  |
| `olive` | Zeytin | *Olea europaea* | 8 m, 90 years | evergreen |  |  |
| `walnut` | Ceviz | *Juglans regia* | 20 m, 80 years | April to May | October to November |  |
| `fig` | İncir | *Ficus carica* | 6.5 m, 40 years | April | October to November |  |
| `almond` | Badem | *Prunus dulcis* | 7 m, 35 years | March to April | October to November | February to March |
| `cherry` | Kiraz | *Prunus avium* | 13 m, 45 years | April | October to November | March to April |
| `apple` | Elma | *Malus domestica* | 6.5 m, 35 years | April | October to November | April to May |
| `orange` | Portakal | *Citrus sinensis* | 6 m, 30 years | evergreen |  |  |
| `pomegranate` | Nar | *Punica granatum* | 5 m, 30 years | April to May | October to November |  |
| `hazel` | Fındık | *Corylus avellana* | 5 m, 25 years | March to April | October to November |  |
| `judas_tree` | Erguvan | *Cercis siliquastrum* | 8 m, 45 years | April to May | October to November | March to May |
| `laurel` | Defne | *Laurus nobilis* | 8 m, 50 years | evergreen |  |  |
| `strawberry_tree` | Sandal | *Arbutus andrachne* | 7.5 m, 60 years | evergreen |  |  |
| `carob` | Keçiboynuzu | *Ceratonia siliqua* | 9 m, 90 years | evergreen |  |  |
| `terebinth` | Menengiç | *Pistacia terebinthus* | 6 m, 60 years | April | October to November |  |
| `oleaster` | İğde | *Elaeagnus angustifolia* | 8 m, 40 years | April | November to December |  |

## The time of the year

```xml
<robosim:weather sky="few_clouds" season="autumn"/>
```

`season` is `spring`, `summer`, `autumn`, `winter`, or a month with its share: 4.5 is the middle of April. It can change while the simulation runs: the
slider "Season of the trees" in the window, `set_weather(season="10.6")` for an AI agent, `world.tell("weather", "season=10.6")` in Python, and the
last column of a [camera path](video.md). When nothing is said the trees follow the `month` of the [temperature](weather.md), else it is July.

Each species has its own dates. Leaves open one by one, turn from their edge to their veins, fall one by one, and leave the twigs bare; almonds and
Judas trees blossom before they have leaves. No two trees of a kind are equally far.
Beams of a LiDAR follow the same rule: they pass through a bare crown and stop at the twigs.

A leaf image `X.png` of your own model changes with the seasons when a text file `X.png.season` lies beside it:

| Line | |
|---|---|
| `picture FILE` | red: which leaf this is, 0 to 1; green: how near to its veins; blue and alpha: light and cover of the bare twigs |
| `bloom FILE FROM TO` | flowers with their cover, and their months |
| `out A B` | the months in which the first and the last leaf open |
| `turn A B`, `fall A B` | the same for turning and falling |
| `late S` | share of the dead leaves that stay until spring, as on oaks |
| `autumn R G B  R G B  R G B` | the colours leaves go through, linear |
| `twig R G B` | the colour of the twigs |

The whole number of a leaf's v coordinate tells how much of the sky it sees: 64 (none) to 95 (all of it). What lies deep in a crown is dark, also from afar.
Wood (meshes whose names end in `_stem` or `_upper`, drawn in copies) tells the same in the multiples of 128 in its v: 128 (none) to 2048 (all).

## Forests

![Four forests at two times of the year](images/forests.jpg)

| World | | Trees | Below them |
|---|---|---|---|
| `forest_turkish_pine` | Kızılçam ormanı, Taurus, 0 to 1200 m | turkish_pine 93 %, black_pine 3 %, greek_juniper 4 % | kermes_oak, laurel, strawberry_tree, terebinth, carob, olive |
| `forest_black_pine` | Karaçam ormanı, Anatolia, 900 to 1700 m | black_pine 90 %, scots_pine 6 %, turkey_oak 4 % | greek_juniper, sessile_oak |
| `forest_scots_pine` | Sarıçam ormanı, Sarıkamış, 1500 to 2400 m | scots_pine 93 %, aspen 5 %, birch 2 % | rowan, aspen |
| `forest_cedar` | Sedir ormanı, Taurus, 1200 to 2000 m | cedar 62 %, taurus_fir 18 %, greek_juniper 14 %, black_pine 6 % | greek_juniper, terebinth |
| `forest_black_sea` | Karadeniz karışık ormanı, Kaçkar and Bolu, 400 to 1600 m | oriental_beech 42 %, oriental_spruce 16 %, nordmann_fir 18 %, sweet_chestnut 10 %, hornbeam 8 %, sycamore_maple 4 %, silver_linden 2 % | hazel, rowan, yew, laurel |
| `forest_oak` | Meşe ormanı, Istranca and inner Anatolia, 200 to 1300 m | turkey_oak 38 %, sessile_oak 30 %, pedunculate_oak 14 %, hornbeam 12 %, field_maple 6 % | hazel, field_maple, judas_tree, hornbeam |
| `forest_river` | Dere boyu, along rivers everywhere | oriental_plane 24 %, white_willow 24 %, alder 20 %, white_poplar 14 %, ash 10 %, elm 8 % | hazel, fig, oleaster |
| `forest_sweetgum` | Sığla ormanı, Köyceğiz and Marmaris, 0 to 400 m | sweetgum 86 %, alder 8 %, oriental_plane 6 % | laurel, fig |

```
./forest.py black_sea --season autumn
./forest.py oak --age 0.9 --density 0.7 --glades 0.2 --seed 5 --as old_oaks
```

Trees compete: where two crowns would grow through each other the weaker tree is gone, and young ones fill the gaps.

A forest is 2.5 km wide and has stands as real ones do: thickets, grown forest, and old trees with room around them. Each species has places of 30 to
80 m where it is common, with single trees of others among them, and keeps its share of the whole. Broad trees grow at the edges of glades and of the road, bushes and seedlings where light falls. The origin is a glade beside
the road; the trunks around it can be hit. Under the trees it is dark: little of the sky reaches the floor and the trunks. Outside the 2.5 km the wood goes on
over hills: trees with simple crowns, thinning out over 900 m, and up to the horizon a mesh that nothing can hit, painted with crowns that run into each other, whose colours follow the season where most trees shed their leaves. Some trees are dead: tall grey ones, in groups in the stands of their kind, with some green ones left, as bark beetles
leave them (`tree_dead_spruce`, `tree_dead_pine`, `tree_dead_oak`), about 7 of 100 in `forest_black_sea` and 1 to 2 elsewhere; one of forty broad trees turns yellowish in summer, and brown leaves lie on the ground from October on.
Grass and herbs go on for 2 to 10 m below the first trees of a glade, and near the origin they leave no holes. The feet of the trunks are dark with soil and carry moss, most of it on the north side. Trunks in a stand lean and sway a little. Trunks spread into roots where they meet the ground, and dead branches lie on the floor, brown with some moss on top.
A dead spruce has lost its needles: one sees through its boughs, near and from afar. Twigs, limbs and thin trunks lie on the floor within 240 m of the origin.
In winter broad trees are bare, down to their twigs, which all hang on boughs, and snow lies in cushions on needles, thinly on twigs, and on the ground between them.

## In the wind

Trees, bushes and grass move with the [wind](wind.md) that the vehicles feel, in its direction and as strongly as it blows at the moment, in gusts that come across the forest.
A tree is a spring with its foot in the ground: a gust bends it along the wind, and when it is over the trunk swings back, beyond where it stands in calm air, and again; across the wind it
swings less. The wind decides how far it swings, its height how often: about once in 5 seconds at 30 m (0.2 Hz), in 3 seconds at 10 m, with some difference from tree to tree. So it was measured:
0.18 to 0.25 Hz for [tall beeches](https://besjournals.onlinelibrary.wiley.com/doi/10.1111/2041-210X.70173), 0.26 to 0.37 Hz for [Sitka spruces](https://felix-rz.github.io/pdf/2021_Review.pdf),
0.34 Hz for a [silver maple](https://auf.isa-arbor.com/content/40/3/125). Trunks bend little: two Scots pines of 9.5 and 13.5 m were measured to bend by less than 2 and 5 cm at the middle of the crown in 4 to 8 m/s. What one sees in a light wind are the
ends: thin tops, boughs that go up and down twice as often as the trunk, now here, now there, and leaves that flutter a little. In a storm the crowns stream with the wind, and gusts run through them: at 19 m/s the top of a tree of 20 m swings by one to two metres. The shoots of a weeping willow hang free and stream like flags: 4 degrees from the plumb line at 3 m/s, some 50 at 19 m/s. Without wind all stand still. The forests have a light breeze of 3 m/s; `speed=0` ends it.

In the window they move up to 140 m from the camera, in films and training data up to 320 m, a little less towards the end; farther away it would be less than a pixel. In the window the shadows of the trees stay where they are, since to draw them anew in each
picture would double its time; in films they move. What things hit stays where it is, too: the physics does not know that a trunk leans.
`scripts/trees_test.py` films it.

## What a forest costs

A tree is drawn in six steps, the farther the simpler: all its leaves, boughs from about 50 m on, then fewer and larger ones from 75, 120, 330 and 750 m on (metres for a tree of
14 m; tall ones change later). Every step is a crown of boughs, never a picture of a whole tree: such a picture takes the light in another way, and one sees the tree change.
One step fades into the next, and all have the same height and width. Whoever looks at one tree for some seconds sees the change all the same, and in training data it is a tree
that turns into another. So in a take of a film whose way is known ([video.md](video.md)) no tree changes: each keeps one mesh from the first picture to the last, the one for the
place where the camera comes nearest to it. There, along with a vehicle, whose way nobody knows before, and while training data are taken
([dataset.md](dataset.md)), the steps begin eight times farther off: from the air one sees that a simpler fir has few and large boughs, like a fern. A picture of a bough holds as many twigs as its surface is wide, so leaves keep their size:
with too few of them a far crown looks like a lettuce.
Twigs and needles are thinner than a pixel from some ten metres on: the smaller copies of their images are made so that each shows as much of a twig as the image itself does. In films and training data larger copies are taken up to 400 m, in the window up to 140 m, for in the small ones
the twigs of a dead tree run together into something like pale leaves, and those of a beech into leaves a metre wide; in the window the copies are not so large, since they cost speed.
On the twigs of firs and spruces each shoot has its own light and the needles are dark at their feet: in one even green such a twig looks near by like the lobed leaf of an oak.
Without that a crown fades away when one comes near, and a bare trunk is left. So a quarter of a million trees and bushes fit into one picture. On a Radeon RX 7800 XT the window shows
`forest_black_sea` at 1920 x 1080 with 35 to 39 pictures a second from the ground in the middle of it, and a film of the best quality from the air takes 0.13 s a picture.
In the window a tree still changes at these distances: twice as far costs a quarter of the speed, four times as far half of it (`foliage.LODDistanceScale=2`, in the console).

## Beside real pictures

The forests are meant for training data, so they are compared with pictures of real drones and not with what looks nice. `scripts/compare_pictures.py REAL... -- SIMULATED...`
measures both sets. Here: 15 pictures of a mixed forest in Lithuania, taken straight down from 100 m, and three of `forest_black_sea` from the same height
with the same angle of view, in August.

| 15 real, 3 simulated pictures | real | from, to | robosim |
|---|---|---|---|
| lightness of the darkest twentieth, 0 to 100 | 8.4 | 5.4 to 14.1 | 12.0 |
| lightness of the middle | 48.6 | 39.4 to 51.7 | 35.8 |
| lightness of the lightest twentieth | 83.3 | 81.0 to 84.2 | 81.8 |
| share of nearly black, % | 10.6 | 5.7 to 20.6 | 9.4 |
| colourfulness of what is lit | 26.1 | 18.4 to 33.4 | 30.9 |
| colourfulness of the shadows | 7.3 | 6.4 to 11.7 | 9.8 |
| hue of what is lit, degrees; 90 yellow, 180 green | 125.0 | 116.4 to 132.6 | 125.6 |
| hues of what is lit: from the 10th to the 90th of a hundred, degrees | 29.8 | 17.4 to 111.8 | 17.3 |
| contrast of leaves: up to 2 pixels | 8.9 | 7.8 to 9.3 | 8.2 |
| contrast of boughs: 2 to 10 pixels | 8.6 | 7.9 to 9.1 | 7.5 |
| contrast of crowns: 10 to 60 pixels | 11.7 | 10.6 to 13.7 | 10.6 |

Eight of the eleven lie where eight of ten real pictures lie, the other three just outside: straight from above the middle tones are still darker than in that forest,
boughs stand out a little less, and the greens in the sun are more alike than in most of those pictures.

A wood whose trees are all alike looks made. So the mixture is measured in films from the side, too, against ten pictures from the film of a real drone in sun:

| seen from the side | real | before stands and tones | robosim |
|---|---|---|---|
| hues of the crowns: from the 10th to the 90th of a hundred, degrees | 39 | 10 to 21 | 17 to 29 |
| difference in colour between stands | 9.0 | 6.1 to 7.5 | 5.6 to 7.4 |
| dead trees, % of the picture | 12.9 | 0.1 to 0.3 | 1.7 to 2.2 |

The real forest had an outbreak of bark beetles; so many dead trees are not the rule, and here are fewer by intention.

Films from the side, from a small aircraft and a multicopter in sun and below a closed sky, were set beside real ones, too:
with a third of sky in the picture a real camera leaves a forest below closed clouds at a lightness of 15 to 30, here it is 10 to 25. From the start, four things made the most difference: dark gaps between and inside the crowns, boughs that keep their gaps when they are only a few pixels
large (without them each looks like one huge leaf), far trees that are still crowns of boughs, and the sharpening that every camera does.

Shadows and greens were set after six real drone films from Europe, North America and Japan, light and colour in CIELAB:

| | real films | before | robosim |
|---|---|---|---|
| share of nearly black (L* below 8), % | 0.3 to 2.7; one 23.5 | 8 to 14 | 0 to 2.6 |
| green (a*) at L* 25 to 40; five films in leaf | -9.8 to -21.9 | -8.2 to -9.3 | -10.2 to -11.8 |
| green (a*) at L* 40 to 60; the same | -12.5 to -31.0 | -10.4 to -12.2 | -13.2 to -14.9 |
| middle lightness among the trunks | 34 to 43 | 53 in a wood of oaks | 34 to 39 |

In films the leaves keep still: what differs between two pictures after the motion of the camera is taken away is 0.05 to 0.14 of the contrast, in the real films 0.07 to 0.14.
`scripts/trees_test.py` watches it.

What you will still notice beside a photograph: crowns of broad trees in full sun are paler and run into each other, and the high grass grows only within
150 m of the origin; other meadows are ground with tufts painted on it.

For training, mix as many places, seasons and hours as you can: [a study of detection in forests](https://pmc.ncbi.nlm.nih.gov/articles/PMC13356082/) found that more different scenes helped more than more
pictures. Models trained on simulated pictures alone [lose much on real ones](https://arxiv.org/abs/2604.13722), so add some real ones.
[UE5-Forest](https://arxiv.org/abs/2603.15304) is a similar work with scanned trees.

The real pictures: [Zenodo 17311327](https://zenodo.org/records/17311327), CC BY 4.0; they are not part of robosim.
