"""The trees of Turkey, by numbers: forests of the Black Sea, the Marmara and the Taurus, orchards, streets and river banks.

height, width: metres of a full-grown tree in the open; years: when it is full-grown; trunk: its diameter then, 1.3 m above the ground;
base: where the crown begins, share of the height; widest, foot, roof, round: the outline of the crown, see grow.crown_radius;
limbs, angle, leader, droop: see grow.py; bark: image, metres it shows, colour that it is multiplied with;
leaf: see leaves.leaf; size: length of a leaf without its stalk, m; colour: linear; under: colour of the lower side, share of leaves that show it;
out, turn, fall: months when the first and the last leaf opens, changes, falls; autumn: the colours it goes through; late: share of dead leaves kept in winter;
needle: see leaves.spray; bloom, fruit, cones: the same."""

YELLOW, GOLD, ORANGE = (.46, .33, .030), (.42, .235, .018), (.42, .140, .014)
RED, WINE, BROWN = (.34, .042, .014), (.15, .018, .020), (.170, .088, .034)
TAN, OLIVE, RUST = (.235, .145, .062), (.215, .205, .045), (.250, .095, .026)

SMOOTH = dict(widest=.45, base=.55, tip=.85)
OAK = dict(widest=.62, base=.95, tip=.55)
FINGER = dict(width=.52, widest=.52, base=.75, tip=1.0, teeth=(5, .30))

# Times of the usual tree at 500 m above the sea in the middle of Anatolia.
USUAL = dict(out=(4.2, 4.95), turn=(9.9, 10.9), fall=(10.4, 11.7), late=0.0, autumn=(YELLOW, GOLD, BROWN), twig=(.110, .085, .058))


def broad(tr, latin, **k):
    return {**USUAL, "tr": tr, "latin": latin, "spray": .75, "leafy": .75, "room": .45, "droop": .02, **k}


def ever(tr, latin, **k):
    """Green all year."""
    return {"tr": tr, "latin": latin, "spray": .75, "leafy": .75, "room": .45, "droop": .02, **k}


SPECIES = {
    # ---- conifers ----
    "turkish_pine": ever("Kızılçam", "Pinus brutia", height=22, width=11, years=70, trunk=.55, base=.34, widest=.42, roof=1.7, limbs=16, angle=(78, 38), leader=.88, clump=.13, gaps=-.10, young="cone",
                         bark=("pine_bark", 1.4, (1.15, .92, .80)), needle=dict(kind="pine", long=0.123, many=782, brush=0.12, shoots=8, curl=.18), colour=(.074, .108, .030), cones=(.7, .075, (.19, .085, .035)), whorls=.62, whorl_angle=(82, 42)),
    "black_pine": ever("Karaçam", "Pinus nigra pallasiana", height=26, width=9.5, years=110, trunk=.60, base=.36, widest=.45, roof=2.6, limbs=20, angle=(88, 48), leader=.92, clump=.12, gaps=-.15, plates=1.6, young="cone",
                       bark=("pine_bark", 1.6, (.88, .86, .88)), needle=dict(kind="pine", long=0.106, many=1200, brush=0.13, shoots=8, curl=.05, wide=.0009), colour=(.040, .068, .026), cones=(.5, .06, (.20, .12, .055)), whorls=.60, whorl_angle=(92, 55)),
    "scots_pine": ever("Sarıçam", "Pinus sylvestris", height=26, width=8, years=100, trunk=.50, base=.50, widest=.45, roof=1.9, limbs=17, angle=(84, 40), leader=.90, clump=.13, gaps=-.02, young="cone", bark_high=(2.2, 1.10, .55),
                       bark=("pine_bark", 1.4, (1.05, .85, .74)), needle=dict(kind="pine", long=0.049, many=1500, brush=0.21, shoots=11, curl=0), colour=(.056, .088, .040), cones=(.6, .042, (.17, .12, .07)), whorls=.52, whorl_angle=(86, 46)),
    "stone_pine": ever("Fıstık çamı", "Pinus pinea", height=17, width=14, years=80, trunk=.60, base=.60, widest=.40, foot=.62, roof=2.0, limbs=18, angle=(62, 42), leader=.55, clump=.10, gaps=-.35,
                       bark=("pine_bark", 1.6, (1.12, .82, .70)), needle=dict(kind="pine", long=0.115, many=1096, brush=0.13, shoots=8, curl=.05), colour=(.050, .092, .028), cones=(.35, .10, (.21, .10, .045))),
    "aleppo_pine": ever("Halep çamı", "Pinus halepensis", height=17, width=10, years=60, trunk=.45, base=.32, widest=.48, roof=1.8, limbs=15, angle=(74, 35), leader=.72, clump=.12, gaps=.0, young="cone",
                        bark=("pine_bark", 1.3, (.95, .85, .80)), needle=dict(kind="pine", long=0.072, many=1300, brush=0.17, shoots=9, curl=.12), colour=(.088, .124, .044), cones=(1.0, .08, (.17, .08, .035)), whorls=.60, whorl_angle=(80, 42)),
    "oriental_spruce": ever("Doğu ladini", "Picea orientalis", height=32, width=7.5, years=110, trunk=.65, base=.06, whorl=True, whorls=.55, whorl_angle=(104, 46),
                            bark=("pine_bark", 1.2, (0.45, 0.45, 0.46)), needle=dict(kind="spruce", long=.0085, many=2600, wide=.0009), colour=(.046, .087, .053), cones=(.25, .07, (.19, .10, .05))),
    "nordmann_fir": ever("Uludağ göknarı", "Abies nordmanniana", height=32, width=8.5, years=120, trunk=.80, base=.07, whorl=True, whorls=.62, whorl_angle=(98, 54),
                         bark=("chinese_hackberry_bark", 1.6, (0.50, 0.50, 0.51)), needle=dict(kind="fir", long=.026, many=900, wide=.0013), colour=(.046, .095, .060)),
    "taurus_fir": ever("Toros göknarı", "Abies cilicica", height=25, width=7.0, years=110, trunk=.60, base=.05, whorl=True, whorls=.58, whorl_angle=(96, 50),
                       bark=("chinese_hackberry_bark", 1.6, (0.59, 0.58, 0.57)), needle=dict(kind="fir", long=.030, many=760, wide=.0011), colour=(.054, .097, .064)),
    "cedar": ever("Toros sediri", "Cedrus libani", height=24, width=15, years=150, trunk=1.0, base=.16, widest=.30, foot=.60, roof=3.2, limbs=24, angle=(88, 58), leader=.90, droop=-.02, plates=1.9, gaps=-.5, young="cone",
                  bark=("jolcham_oak_bark_01", 1.0, (.62, .60, .60)), needle=dict(kind="cedar", long=.024), colour=(.043, .077, .050), cones=(.6, .075, (.23, .17, .10)), whorls=.60, whorl_angle=(86, 48)),
    "cypress": ever("Servi", "Cupressus sempervirens", height=20, width=2.8, years=70, trunk=.40, base=.03, widest=.30, limbs=46, angle=(22, 9), leader=.97, droop=-.30,
                    bark=("chinese_cedar_bark", 1.0, (.95, .90, .85)), needle=dict(kind="scale", long=.0030, many=6500, gap=.022), colour=(.024, .048, .021), room=.36, spray=.6, leafy=1.0, cones=(1.2, .028, (.17, .13, .08))),
    "arizona_cypress": ever("Mavi servi", "Cupressus arizonica", height=14, width=5.0, years=40, trunk=.35, base=.05, widest=.16, foot=.7, roof=1.2, round=.9, limbs=40, angle=(52, 26), leader=.97, droop=-.10,
                            bark=("chinese_cedar_bark", 1.0, (1.1, .72, .55)), needle=dict(kind="scale", long=.0030, many=6000, gap=.024), colour=(.088, .125, .110), room=.42, spray=.7, leafy=.9),
    "greek_juniper": ever("Boylu ardıç", "Juniperus excelsa", height=12, width=6.5, years=200, trunk=.60, base=.10, widest=.36, roof=1.7, limbs=26, angle=(58, 24), leader=.86, droop=-.05, clump=.13, gaps=-.35,
                          bark=("chinese_cedar_bark", .9, (1.0, .88, .78)), needle=dict(kind="scale", long=.0026, many=6500, gap=.020), colour=(.052, .080, .048), room=.36, spray=.6, leafy=.95, cones=(1.5, .010, (.05, .05, .09))),
    "yew": ever("Porsuk", "Taxus baccata", height=11, width=8, years=150, trunk=.55, base=.10, widest=.38, limbs=22, angle=(76, 34), leader=.75, droop=.08,
                bark=("chinese_cedar_bark", 1.0, (.95, .70, .58)), needle=dict(kind="fir", long=.024, many=800, wide=.0013), colour=(.020, .038, .015), room=.40, leafy=.9, cones=(1.0, .010, (.45, .03, .02))),

    # ---- forests of leaf trees ----
    "oriental_beech": broad("Doğu kayını", "Fagus orientalis", height=30, width=15, years=120, trunk=.80, base=.26, widest=.44, limbs=20, angle=(64, 26), leader=.80, bark=("japanese_zelkova_bark", 1.6, (.43, .435, .425)),
                            leaf=dict(width=.56, **SMOOTH, veins=10, stalk=.10), size=.090, colour=(.056, .100, .024), autumn=(YELLOW, ORANGE, RUST), out=(4.35, 4.9), turn=(9.9, 10.8), fall=(10.5, 11.7), late=.06, flat=True),
    "pedunculate_oak": broad("Saplı meşe", "Quercus robur", height=25, width=19, years=160, trunk=1.1, base=.20, widest=.38, limbs=16, angle=(82, 30), leader=.70, bark=("jolcham_oak_bark_01", 1.0, (1.0, 1.0, 1.0)),
                             leaf=dict(width=.62, **OAK, lobes=(4.6, .42, .8), veins=5, stalk=.05), size=.110, colour=(.060, .094, .028), autumn=(OLIVE, TAN, BROWN), out=(4.5, 5.2), turn=(10.2, 11.2), fall=(10.9, 12.3), late=.10),
    "turkey_oak": broad("Saçlı meşe", "Quercus cerris", height=24, width=15, years=130, trunk=.80, base=.26, widest=.45, limbs=16, angle=(66, 25), leader=.80, bark=("jolcham_oak_bark_01", 1.0, (.80, .76, .74)),
                        leaf=dict(width=.44, widest=.52, base=.7, tip=.8, lobes=(6.5, .50, 1.4), veins=7, stalk=.12), size=.110, colour=(.052, .086, .026), autumn=(OLIVE, GOLD, BROWN), out=(4.5, 5.2), turn=(10.3, 11.3), fall=(11.0, 12.4), late=.22),
    "sessile_oak": broad("Sapsız meşe", "Quercus petraea", height=24, width=14, years=150, trunk=.80, base=.28, widest=.45, limbs=17, angle=(66, 26), leader=.80, bark=("jolcham_oak_bark_01", 1.0, (1.08, 1.04, 1.0)),
                         leaf=dict(width=.60, widest=.52, base=.75, tip=.7, lobes=(5.5, .33, .8), veins=6, stalk=.17), size=.105, colour=(.060, .098, .028), autumn=(YELLOW, TAN, BROWN), out=(4.4, 5.1), turn=(10.1, 11.1), fall=(10.8, 12.2), late=.15),
    "holm_oak": ever("Pırnal meşesi", "Quercus ilex", height=14, width=12, years=100, trunk=.55, base=.17, widest=.42, limbs=18, angle=(74, 28), leader=.60, bark=("jolcham_oak_bark_01", 1.0, (.72, .70, .68)),
                     leaf=dict(width=.42, **SMOOTH, veins=8, stalk=.18), size=.055, colour=(.034, .054, .020), under=((.150, .165, .120), .22)),
    "kermes_oak": ever("Kermes meşesi", "Quercus coccifera", height=5, width=5.0, years=60, trunk=.22, base=.05, widest=.45, limbs=20, angle=(78, 24), leader=.45, bark=("jolcham_oak_bark_01", .8, (.85, .82, .80)),
                       leaf=dict(width=.56, widest=.40, base=.55, tip=.8, teeth=(6, .32), veins=6, stalk=.08), size=.032, colour=(.048, .078, .024), leafy=1.0, room=.40),
    "hornbeam": broad("Gürgen", "Carpinus betulus", height=20, width=11, years=90, trunk=.45, base=.22, widest=.45, limbs=19, angle=(50, 18), leader=.66, bark=("japanese_zelkova_bark", 1.4, (.50, .50, .49)),
                      leaf=dict(width=.54, widest=.42, base=.6, tip=1.05, teeth=(16, .10), veins=12, stalk=.13), size=.080, colour=(.064, .108, .028), autumn=(YELLOW, GOLD, BROWN), turn=(9.8, 10.7), fall=(10.4, 11.6), late=.12),
    "sweet_chestnut": broad("Anadolu kestanesi", "Castanea sativa", height=26, width=17, years=130, trunk=1.1, base=.22, widest=.42, limbs=17, angle=(70, 28), leader=.75, bark=("jolcham_oak_bark_01", 1.2, (.92, .86, .80)),
                            leaf=dict(width=.36, widest=.48, base=.7, tip=1.0, teeth=(17, .20), veins=17, stalk=.10, slant=.6), size=.190, colour=(.058, .100, .024), autumn=(YELLOW, GOLD, BROWN), out=(4.5, 5.2), hang=.9,
                            bloom=dict(form="plain", colour=(.55, .52, .22), size=.009, share=.30, many=26, spike=.17, time=(6.2, 7.1))),
    "silver_linden": broad("Gümüşi ıhlamur", "Tilia tomentosa", height=23, width=14, years=90, trunk=.75, base=.18, widest=.36, limbs=19, angle=(66, 24), leader=.85, droop=.06, bark=("bark_brown_02", 1.0, (.95, .95, .95)),
                           leaf=dict(width=.86, widest=.32, base=.42, tip=1.15, teeth=(18, .07), heart=.09, veins=6, stalk=.42), size=.090, colour=(.052, .092, .026), under=((.26, .30, .24), .28), autumn=(YELLOW, YELLOW, BROWN),
                           bloom=dict(form="plain", colour=(.62, .58, .28), size=.011, share=.35, many=5, time=(5.9, 6.7))),
    "ash": broad("Dişbudak", "Fraxinus angustifolia", height=26, width=14, years=90, trunk=.70, base=.28, widest=.50, limbs=15, angle=(52, 24), leader=.80, bark=("tree_bark_03", 1.0, (.90, .90, .88)),
                 leaf=dict(kind="feather", pairs=5, size=.30, leaflet=dict(width=.27, widest=.42, base=.8, tip=1.1, teeth=(9, .12)), stalk=.15, veins=7), size=.170, paired=True, gap=.55, colour=(.058, .100, .028), autumn=(YELLOW, GOLD, WINE),
                 out=(4.6, 5.3), turn=(9.6, 10.4), fall=(9.9, 10.9), hang=.9, room=.52, dense=1.1),
    "alder": broad("Kızılağaç", "Alnus glutinosa", height=21, width=9.5, years=60, trunk=.45, base=.24, widest=.42, limbs=21, angle=(62, 28), leader=.92, bark=("bark_brown_01", 1.2, (.80, .78, .76)),
                   leaf=dict(width=.88, widest=.58, base=.62, tip=.45, teeth=(12, .06), veins=7, stalk=.28), size=.075, colour=(.042, .078, .022), autumn=(OLIVE, BROWN, BROWN), turn=(10.8, 11.6), fall=(10.8, 12.0), fruit=(1.6, .008, (.05, .035, .025), 3)),
    "elm": broad("Ova karaağacı", "Ulmus minor", height=24, width=14, years=90, trunk=.75, base=.22, widest=.56, limbs=15, angle=(54, 22), leader=.72, bark=("jolcham_oak_bark_01", 1.0, (.82, .78, .74)),
                 leaf=dict(width=.60, widest=.48, base=.55, tip=1.0, teeth=(17, .13), veins=12, stalk=.09), size=.068, colour=(.052, .090, .024), autumn=(YELLOW, YELLOW, BROWN), out=(4.1, 4.8)),
    "sycamore_maple": broad("Dağ akçaağacı", "Acer pseudoplatanus", height=25, width=16, years=100, trunk=.75, base=.20, widest=.42, limbs=16, angle=(64, 24), leader=.76, bark=("trident_maple_bark", 1.3, (.90, .88, .86)),
                            leaf=dict(kind="hand", fingers=[(0, 1.0, dict(FINGER, width=.60)), (46, .86, dict(FINGER, width=.58)), (102, .50, dict(FINGER, width=.60))], stalk=.55, veins=5), size=.125, paired=True, colour=(.048, .084, .024), autumn=(YELLOW, GOLD, BROWN), room=.52),
    "norway_maple": broad("Çınar yapraklı akçaağaç", "Acer platanoides", height=20, width=14, years=80, trunk=.60, base=.20, widest=.44, limbs=16, angle=(58, 22), leader=.72, bark=("bark_willow_02", 1.3, (.88, .88, .86)),
                          leaf=dict(kind="hand", fingers=[(0, 1.0, dict(FINGER, width=.46, teeth=(3, .45))), (48, .92, dict(FINGER, width=.46, teeth=(3, .45))), (100, .60, dict(FINGER, width=.44, teeth=(2, .4)))], stalk=.70, veins=4), size=.120, paired=True, colour=(.058, .102, .026),
                          autumn=(YELLOW, ORANGE, RED), turn=(9.7, 10.6), fall=(10.3, 11.4), room=.50),
    "field_maple": broad("Ova akçaağacı", "Acer campestre", height=13, width=9.5, years=70, trunk=.40, base=.16, widest=.44, limbs=18, angle=(62, 24), leader=.66, bark=("trident_maple_bark", 1.0, (.95, .88, .80)),
                         leaf=dict(kind="hand", fingers=[(0, 1.0, dict(width=.50, widest=.62, base=.8, tip=.5)), (52, .88, dict(width=.44, widest=.62, base=.8, tip=.5)), (104, .50, dict(width=.5, widest=.6, base=.8, tip=.5))], stalk=.6, veins=3), size=.062, paired=True, colour=(.058, .100, .028),
                         autumn=(YELLOW, GOLD, BROWN)),
    "aspen": broad("Titrek kavak", "Populus tremula", height=20, width=8, years=45, trunk=.38, base=.34, widest=.45, limbs=20, angle=(56, 24), leader=.92, bark=("fever_tree_bark", 1.6, (1.04, .94, 1.12)),
                   leaf=dict(width=1.02, widest=.45, base=.5, tip=.58, teeth=(10, .09), veins=5, stalk=.85), size=.052, colour=(.064, .102, .034), under=((.17, .21, .13), .18), autumn=(YELLOW, GOLD, BROWN), out=(3.9, 4.6), turn=(9.6, 10.4), fall=(10.1, 11.1), hang=.9),
    "birch": broad("Huş", "Betula pendula", skin=1.0, height=20, width=8.5, years=55, trunk=.35, base=.20, widest=.36, limbs=22, angle=(50, 20), leader=.92, droop=.18, bark=("birch", 1.0, (1.0, 1.0, 1.0)),
                   leaf=dict(width=0.78, widest=.30, base=.6, tip=1.25, teeth=(13, .12), veins=6, stalk=.40), size=.048, dense=1.3, colour=(.072, .118, .030), autumn=(YELLOW, YELLOW, GOLD), out=(4.0, 4.7), turn=(9.6, 10.4), fall=(10.1, 11.2), hang=.9, twig=(.085, .045, .035)),
    "rowan": broad("Kuş üvezi", "Sorbus aucuparia", height=11, width=6.5, years=50, trunk=.24, base=.20, widest=.46, limbs=15, angle=(48, 20), leader=.76, bark=("japanese_zelkova_bark", 1.3, (.53, .52, .50)),
                   leaf=dict(kind="feather", pairs=7, size=.26, leaflet=dict(width=.31, **SMOOTH, teeth=(10, .12)), stalk=.15, veins=6), size=.150, gap=.42, colour=(.050, .090, .026), autumn=(GOLD, ORANGE, RED), turn=(9.3, 10.2), fall=(10.0, 11.1),
                   bloom=dict(form="rose", colour=(.80, .78, .68), size=.010, share=.16, many=34, time=(5.2, 5.9)), fruit=(1.5, .0045, (.55, .050, .012), 26), room=.40),
    "sweetgum": broad("Anadolu sığla ağacı", "Liquidambar orientalis", height=20, width=11, years=90, trunk=.60, base=.20, widest=.38, limbs=20, angle=(62, 26), leader=.88, bark=("bark_brown_01", 1.0, (.85, .82, .80)),
                      leaf=dict(kind="hand", fingers=[(0, 1.0, dict(width=.40, widest=.55, base=.8, tip=.8, lobes=(2.4, .28, .9))), (50, .92, dict(width=.38, widest=.55, base=.8, tip=.8, lobes=(2.4, .28, .9))), (104, .66, dict(width=.36, widest=.5, base=.8, tip=.85))], stalk=.6, veins=5), size=.070, colour=(.058, .102, .028),
                      autumn=(GOLD, ORANGE, WINE), turn=(10.4, 11.4), fall=(11.1, 12.3)),

    # ---- rivers, streets, villages ----
    "oriental_plane": broad("Doğu çınarı", "Platanus orientalis", height=30, width=25, years=150, trunk=1.6, base=.15, widest=.42, limbs=15, angle=(74, 28), leader=.62, bark=("bark_platanus", 1.6, (1.0, 1.0, 1.0)),
                            leaf=dict(kind="hand", fingers=[(0, 1.0, dict(width=.36, widest=.52, base=.8, tip=1.0, lobes=(2.6, .30, 1.0))), (44, .92, dict(width=.34, widest=.52, base=.8, tip=1.0, lobes=(2.5, .30, 1.0))), (92, .70, dict(width=.36, widest=.5, base=.8, tip=1.0))], stalk=.35, veins=6), size=.155,
                            colour=(.062, .104, .028), autumn=(YELLOW, TAN, BROWN), out=(4.3, 5.0), turn=(10.2, 11.2), fall=(10.8, 12.4), late=.05, fruit=(.6, .014, (.14, .115, .05), 2), room=.62),
    "white_willow": broad("Ak söğüt", "Salix alba", height=20, width=15, years=50, trunk=.75, base=.15, widest=.50, limbs=15, angle=(56, 24), leader=.68, droop=.12, bark=("bark_willow", 1.2, (.95, .95, .95)),
                          leaf=dict(width=0.21, widest=.42, base=.8, tip=1.15, veins=14, stalk=.07), size=.085, colour=(.090, .128, .058), under=((.17, .22, .13), .22), autumn=(OLIVE, YELLOW, TAN), out=(3.4, 4.1), turn=(10.6, 11.6), fall=(11.0, 12.5), dense=2.38, twig=(.17, .13, .06)),
    "weeping_willow": broad("Salkım söğüt", "Salix babylonica", height=13, width=13, years=35, trunk=.60, base=.22, widest=.46, roof=1.7, round=.72, limbs=13, angle=(58, 20), leader=.88, droop=.10, bumps=2.6, bark=("bark_willow", 1.2, (.92, .90, .86)),
                            leaf=dict(width=0.16, widest=.38, base=.8, tip=1.3, veins=14, stalk=.05), size=.105, colour=(.098, .148, .042), autumn=(YELLOW, YELLOW, TAN), out=(3.2, 3.8), turn=(10.8, 11.7), fall=(11.2, 12.6), dense=2.0, spread=.42, weep=1.0, room=.46, spray=.95, leafy=.95, twig=(.22, .17, .05)),
    "lombardy_poplar": broad("Servi kavağı", "Populus nigra italica", height=26, width=4.6, years=35, trunk=.55, base=.06, widest=.42, limbs=44, angle=(26, 11), leader=.96, droop=-.25, bark=("bark_brown_01", 1.2, (.88, .86, .82)),
                             leaf=dict(width=1.02, widest=.24, base=.5, tip=1.0, teeth=(12, .06), veins=5, stalk=.6), size=.062, colour=(.056, .100, .026), autumn=(YELLOW, YELLOW, BROWN), out=(3.8, 4.5), turn=(9.8, 10.7), fall=(10.3, 11.5), room=.44, spray=.7, leafy=.85),
    "white_poplar": broad("Ak kavak", "Populus alba", height=24, width=13, years=50, trunk=.65, base=.22, widest=.50, limbs=16, angle=(54, 24), leader=.80, bark=("fever_tree_bark", 1.8, (1.12, 1.14, 1.08)),
                          leaf=dict(kind="hand", fingers=[(0, 1.0, dict(width=.66, widest=.45, base=.6, tip=.8, teeth=(3, .22))), (48, .72, dict(width=.5, widest=.5, base=.7, tip=.8, teeth=(2, .2)))], stalk=.5, veins=4), size=.068, colour=(.046, .078, .030), under=((.40, .42, .38), .42), autumn=(YELLOW, GOLD, TAN), out=(3.9, 4.6), hang=.9),
    "horse_chestnut": broad("At kestanesi", "Aesculus hippocastanum", height=22, width=15, years=80, trunk=.80, base=.14, widest=.36, limbs=18, angle=(68, 26), leader=.84, droop=.04, bark=("tree_bark_03", 1.0, (.85, .78, .72)),
                            leaf=dict(kind="fan", fingers=[(0, 1.0), (28, .96), (62, .80), (100, .50)], leaflet=dict(width=.34, widest=.68, base=1.1, tip=.7, teeth=(12, .07)), stalk=.55, veins=13), size=.165, paired=True, colour=(.050, .094, .022), autumn=(YELLOW, GOLD, BROWN), out=(3.9, 4.5), turn=(9.1, 10.2), fall=(9.8, 11.2), hang=.95,
                            bloom=dict(form="plain", colour=(.86, .80, .68), size=.017, share=.18, many=44, spike=.24, time=(4.75, 5.6)), room=.60),
    "black_locust": broad("Yalancı akasya", "Robinia pseudoacacia", height=20, width=11, years=50, trunk=.50, base=.28, widest=.55, limbs=14, angle=(50, 24), leader=.76, gaps=-.35, bark=("jolcham_oak_bark_01", 1.1, (.86, .80, .72)),
                          leaf=dict(kind="feather", pairs=8, size=.17, leaflet=dict(width=.50, widest=.5, base=.5, tip=.5), stalk=.14, veins=5), size=.170, gap=.34, colour=(.072, .120, .038), autumn=(YELLOW, YELLOW, TAN), out=(4.4, 5.1), turn=(9.8, 10.6), fall=(10.1, 11.2), hang=.9,
                          bloom=dict(form="judas", colour=(.86, .84, .76), size=.016, share=.30, many=22, spike=.13, time=(5.0, 5.7))),
    "tree_of_heaven": broad("Kokarağaç", "Ailanthus altissima", height=20, width=13, years=45, trunk=.50, base=.30, widest=.58, limbs=12, angle=(54, 30), leader=.72, bark=("japanese_zelkova_bark", 1.6, (.45, .45, .43)),
                            leaf=dict(kind="feather", pairs=10, size=.18, leaflet=dict(width=.32, widest=.30, base=.6, tip=1.1), stalk=.12, veins=8), size=.380, gap=.17, colour=(.056, .100, .026), autumn=(YELLOW, OLIVE, TAN), out=(4.6, 5.3), turn=(10.0, 10.7), fall=(10.3, 11.3), hang=.9, room=.62),
    "mulberry": broad("Dut", "Morus alba", height=11, width=10, years=50, trunk=.50, base=.17, widest=.42, limbs=17, angle=(68, 28), leader=.55, bark=("bark_brown_02", 1.0, (1.10, .92, .72)),
                      leaf=dict(width=.76, widest=.32, base=.45, tip=1.05, teeth=(12, .10), heart=.07, veins=5, stalk=.3), size=.095, colour=(.060, .112, .024), autumn=(YELLOW, YELLOW, TAN), turn=(10.2, 11.0), fall=(10.6, 11.6)),
    "nettle_tree": broad("Çitlembik", "Celtis australis", height=19, width=15, years=90, trunk=.70, base=.18, widest=.46, limbs=17, angle=(66, 26), leader=.68, bark=("japanese_hackberry_bark", 1.5, (.95, .95, .94)),
                         leaf=dict(width=.40, widest=.28, base=.55, tip=1.45, teeth=(15, .12), veins=5, stalk=.13), size=.095, colour=(.058, .096, .030), autumn=(YELLOW, OLIVE, TAN), out=(4.4, 5.1), turn=(10.2, 11.1), fall=(10.7, 11.8)),
    "eucalyptus": ever("Okaliptüs", "Eucalyptus camaldulensis", height=30, width=15, years=40, trunk=.90, base=.34, widest=.55, limbs=13, angle=(48, 24), leader=.78, droop=.10, clump=.13, gaps=-.05, bark=("bark_platanus", 2.0, (1.18, 1.05, .92)),
                       leaf=dict(width=.12, widest=.32, base=.8, tip=1.3, veins=16, stalk=.10), size=.170, colour=(.082, .114, .062), hang=1.0, dense=1.1, tilt=.8, room=.62),

    # ---- orchards and the shrubs of the Mediterranean ----
    "olive": ever("Zeytin", "Olea europaea", height=8, width=8, years=90, trunk=.55, base=.15, widest=.46, limbs=12, angle=(64, 26), leader=.50, clump=.14, gaps=-.35, bark=("tree_bark_03", .9, (.95, .95, .92)),
                  leaf=dict(width=.21, widest=.48, base=.7, tip=.75, veins=6, stalk=.07), size=.074, paired=True, colour=(.100, .158, .092), under=((.30, .33, .26), .42), room=.40, leafy=1.0, dense=3.4, fruit=(1.5, .008, (.040, .035, .035), 2)),
    "walnut": broad("Ceviz", "Juglans regia", height=20, width=17, years=80, trunk=.75, base=.16, widest=.40, limbs=14, angle=(72, 28), leader=.62, bark=("jolcham_oak_bark_01", 1.3, (1.25, 1.22, 1.18)),
                    leaf=dict(kind="feather", pairs=3, size=.42, leaflet=dict(width=.48, **SMOOTH), stalk=.18, veins=10, free=.2), size=.260, gap=.30, colour=(.068, .110, .030), autumn=(OLIVE, TAN, BROWN), out=(4.6, 5.3), turn=(9.8, 10.5), fall=(10.1, 11.0), fruit=(.8, .022, (.085, .125, .035)), hang=.9, room=.60),
    "fig": broad("İncir", "Ficus carica", height=6.5, width=7.5, years=40, trunk=.28, base=.08, widest=.45, limbs=16, angle=(74, 28), leader=.40, bark=("japanese_zelkova_bark", 1.4, (.63, .62, .60)),
                 leaf=dict(kind="hand", fingers=[(0, 1.0, dict(width=.46, widest=.62, base=.9, tip=.5)), (42, .90, dict(width=.42, widest=.62, base=.9, tip=.5)), (92, .58, dict(width=.52, widest=.55, base=.8, tip=.5))], stalk=.4, veins=5), size=.180, colour=(.064, .108, .028), autumn=(YELLOW, YELLOW, BROWN), out=(4.1, 4.9),
                 turn=(10.2, 11.1), fall=(10.6, 11.7), fruit=(1.2, .020, (.075, .095, .035)), room=.60, twigs=.2),
    "almond": broad("Badem", "Prunus dulcis", height=7, width=6.5, years=35, trunk=.28, base=.16, widest=.50, limbs=14, angle=(52, 24), leader=.50, bark=("sakura_bark", .8, (.55, .50, .48)),
                    leaf=dict(width=0.29, widest=.40, base=.7, tip=1.05, teeth=(14, .08), veins=10, stalk=.2), size=.085, dense=1.7, colour=(.070, .110, .036), autumn=(YELLOW, GOLD, TAN), out=(3.4, 4.1), turn=(10.2, 11.0), fall=(10.6, 11.6),
                    bloom=dict(colour=(.86, .62, .66), size=.036, share=.62, many=.8, along=True, time=(2.3, 3.6))),
    "cherry": broad("Kiraz", "Prunus avium", height=13, width=9, years=45, trunk=.38, base=.17, widest=.42, limbs=17, angle=(56, 24), leader=.80, bark=("sakura_bark", .8, (.90, .78, .74)),
                    leaf=dict(width=.48, widest=.55, base=.7, tip=1.05, teeth=(18, .09), veins=9, stalk=.28), size=.105, colour=(.054, .094, .026), autumn=(GOLD, ORANGE, RED), out=(4.2, 4.8), turn=(9.8, 10.7), fall=(10.3, 11.4), hang=1.0,
                    bloom=dict(colour=(.88, .85, .82), size=.028, share=.75, many=2.6, along=True, time=(3.9, 4.7))),
    "apple": broad("Elma", "Malus domestica", height=6.5, width=6.5, years=35, trunk=.26, base=.17, widest=.45, limbs=14, angle=(70, 28), leader=.52, bark=("trident_maple_bark", .9, (.80, .76, .72)),
                   leaf=dict(width=.60, **SMOOTH, teeth=(16, .07), veins=7, stalk=.28), size=.078, colour=(.054, .092, .028), autumn=(OLIVE, YELLOW, TAN), turn=(10.2, 11.1), fall=(10.7, 11.8),
                   bloom=dict(colour=(.90, .76, .76), size=.038, share=.45, many=1.6, along=True, time=(4.35, 5.1)), fruit=(1.6, .034, (.42, .035, .020))),
    "orange": ever("Portakal", "Citrus sinensis", height=6, width=5.5, years=30, trunk=.22, base=.10, widest=.44, limbs=18, angle=(66, 24), leader=.60, bark=("japanese_zelkova_bark", 1.0, (.46, .45, .42)),
                   leaf=dict(width=.46, **SMOOTH, veins=8, stalk=.18), size=.090, colour=(.032, .068, .014), room=.40, leafy=1.0, fruit=(1.9, .037, (.62, .190, .010))),
    "pomegranate": broad("Nar", "Punica granatum", height=5, width=4.6, years=30, trunk=.16, base=.06, widest=.50, limbs=18, angle=(54, 22), leader=.45, bark=("bark_brown_01", .8, (.95, .90, .82)),
                         leaf=dict(width=0.33, widest=.5, base=.7, tip=.7, veins=7, stalk=.08), size=.052, dense=1.7, paired=True, colour=(.066, .108, .026), autumn=(YELLOW, YELLOW, GOLD), out=(4.3, 5.0), turn=(10.4, 11.2), fall=(10.9, 11.9), fruit=(1.0, .040, (.40, .045, .025)), room=.42),
    "hazel": broad("Fındık", "Corylus avellana", height=5, width=5.5, years=25, trunk=.11, base=.03, widest=.52, limbs=22, angle=(44, 14), leader=.45, bark=("japanese_zelkova_bark", 1.0, (.50, .43, .37)),
                   leaf=dict(width=.88, widest=.52, base=.5, tip=.75, teeth=(14, .10), heart=.05, veins=7, stalk=.13), size=.095, colour=(.056, .098, .026), autumn=(YELLOW, OLIVE, TAN), out=(3.8, 4.5), turn=(10.0, 10.9), fall=(10.5, 11.6)),
    "judas_tree": broad("Erguvan", "Cercis siliquastrum", height=8, width=8, years=45, trunk=.30, base=.12, widest=.46, limbs=15, angle=(66, 26), leader=.50, bark=("bark_brown_01", 1.0, (.75, .70, .68)),
                        leaf=dict(width=1.06, widest=.42, base=.42, tip=.55, heart=.13, veins=4, stalk=.35), size=.085, colour=(.062, .104, .034), autumn=(YELLOW, YELLOW, TAN), out=(4.6, 5.2), turn=(10.2, 11.0), fall=(10.7, 11.7),
                        bloom=dict(form="judas", colour=(.62, .105, .36), size=.020, share=.95, many=5, along=True, time=(3.95, 5.0))),
    "laurel": ever("Defne", "Laurus nobilis", height=8, width=5.5, years=50, trunk=.22, base=.05, widest=.36, limbs=24, angle=(48, 18), leader=.78, bark=("japanese_zelkova_bark", 1.1, (.38, .37, .35)),
                   leaf=dict(width=.36, **SMOOTH, veins=9, stalk=.1), size=.085, colour=(.036, .064, .018), room=.40, leafy=1.0),
    "strawberry_tree": ever("Sandal", "Arbutus andrachne", height=7.5, width=7, years=60, trunk=.28, base=.16, widest=.48, limbs=13, angle=(66, 28), leader=.50, bark=("fever_tree_bark", 1.4, (1.55, .62, .36)),
                            leaf=dict(width=.48, **SMOOTH, veins=8, stalk=.2), size=.080, colour=(.052, .086, .026), room=.42, leafy=.95),
    "carob": ever("Keçiboynuzu", "Ceratonia siliqua", height=9, width=10, years=90, trunk=.55, base=.12, widest=.42, limbs=18, angle=(76, 28), leader=.52, bark=("bark_brown_01", 1.0, (1.0, .82, .70)),
                  leaf=dict(kind="feather", pairs=4, size=.32, leaflet=dict(width=.66, widest=.55, base=.5, tip=.5), stalk=.12, veins=6, last=False), size=.140, gap=.36, colour=(.034, .060, .020), leafy=1.0),
    "terebinth": broad("Menengiç", "Pistacia terebinthus", height=6, width=5.5, years=60, trunk=.24, base=.12, widest=.46, limbs=15, angle=(66, 26), leader=.50, bark=("tree_bark_03", .9, (.80, .74, .70)),
                       leaf=dict(kind="feather", pairs=4, size=.34, leaflet=dict(width=.42, **SMOOTH), stalk=.12, veins=7), size=.130, gap=.36, colour=(.056, .092, .030), autumn=(GOLD, ORANGE, WINE), out=(4.2, 4.9), turn=(9.9, 10.9), fall=(10.6, 11.7)),
    "oleaster": broad("İğde", "Elaeagnus angustifolia", height=8, width=7, years=40, trunk=.30, base=.13, widest=.50, limbs=14, angle=(62, 28), leader=.50, droop=.08, bark=("bark_brown_01", .9, (.80, .62, .50)),
                      leaf=dict(width=0.28, **SMOOTH, veins=6, stalk=.1), size=.065, colour=(.150, .180, .118), under=((.34, .37, .31), .45), autumn=(OLIVE, TAN, TAN), out=(4.1, 4.9), turn=(10.6, 11.5), fall=(11.0, 12.4), dense=2.04),
}

# Trees that died standing: bark beetles and dry summers leave some in every real forest.
_S = SPECIES
SPECIES["dead_spruce"] = {**_S["oriental_spruce"], "tr": "Kurumuş ladin", "latin": "Picea, dead", "colour": (.182, .167, .152), "tone": (.96, .97, .88), "leafy": .5, "bare": True, "base": .16, "cones": (0,), "twig": (.21, .18, .155), "skin": .3,
                          "needle": dict(kind="spruce", long=.024, many=190, wide=.0012), "bark": ("pine_bark", 1.2, (.95, 1.25, 1.75))}
SPECIES["dead_pine"] = {**_S["turkish_pine"], "tr": "Kurumuş çam", "latin": "Pinus, dead", "colour": (.128, .070, .038), "leafy": .55, "cones": (.8, .09, (.14, .09, .06)), "twig": (.20, .165, .135), "skin": .3,
                        "needle": dict(kind="pine", long=.10, many=800, brush=.14, shoots=9, curl=.3)}
SPECIES["dead_oak"] = {**_S["turkey_oak"], "tr": "Kurumuş meşe", "latin": "Quercus, dead", "autumn": (BROWN, BROWN, TAN), "out": (1, 1.01), "turn": (1, 1.01), "fall": (1.02, 1.03), "late": .10, "twig": (.20, .175, .150), "skin": .3}

# How the leaves of a species differ from those of the others when a whole crown is seen from the air: birches are yellowish, alders and firs bluish, limes grey.
TONES = dict(
    oriental_beech=(.92, 1, .85), sweet_chestnut=(1, .97, .62), hornbeam=(.80, .95, .80), alder=(.68, .82, .78), birch=(1, .90, .50), aspen=(.90, .97, 1), sycamore_maple=(.72, .95, .80),
    silver_linden=(.84, .92, 1), oriental_spruce=(.82, .90, .80), nordmann_fir=(.76, .88, .78), taurus_fir=(.82, .90, .76), cedar=(.92, .95, .80), greek_juniper=(1, .98, .66), scots_pine=(.86, .94, .86),
    black_pine=(.82, .90, .86), turkish_pine=(1, 1, .82), turkey_oak=(.82, .94, .80), sessile_oak=(1, .98, .72), pedunculate_oak=(.82, .92, .80), field_maple=(1, .94, .62), white_willow=(.86, .95, 1),
    white_poplar=(.90, .97, 1), ash=(.88, 1, .70), elm=(.76, .93, .82), oriental_plane=(1, .99, .70), sweetgum=(.95, 1, .74), hazel=(1, .98, .75), rowan=(.92, 1, .80), laurel=(.70, .88, .90), yew=(.74, .85, .78))
for _name, _tone in TONES.items():
    SPECIES[_name]["tone"] = _tone

# What grows together. Shares of the trees; what stands under them. A dead tree stands where the first of its hosts does that grows there.
HOSTS = {"dead_spruce": ("oriental_spruce", "cedar"), "dead_pine": ("turkish_pine", "scots_pine", "black_pine"), "dead_oak": ("turkey_oak", "oriental_beech", "alder")}
FORESTS = {
    "turkish_pine": dict(tr="Kızılçam ormanı", where="Taurus, 0 to 1200 m", trees=dict(dead_pine=.018, turkish_pine=.85, black_pine=.05, greek_juniper=.05, turkey_oak=.02, cypress=.012), under=dict(kermes_oak=.34, laurel=.14, strawberry_tree=.22, terebinth=.14, carob=.08, olive=.08), apart=5.2, floor="dry"),
    "black_pine": dict(tr="Karaçam ormanı", where="Anatolia, 900 to 1700 m", trees=dict(dead_pine=.015, black_pine=.79, scots_pine=.08, turkey_oak=.06, aspen=.025, greek_juniper=.03), under=dict(greek_juniper=.6, sessile_oak=.4), apart=5.0, floor="dry"),
    "scots_pine": dict(tr="Sarıçam ormanı", where="Sarıkamış, 1500 to 2400 m", trees=dict(dead_pine=.015, scots_pine=.835, aspen=.08, birch=.05, rowan=.02), under=dict(rowan=.6, aspen=.4), apart=4.6, floor="grass"),
    "cedar": dict(tr="Sedir ormanı", where="Taurus, 1200 to 2000 m", trees=dict(dead_spruce=.018, cedar=.56, taurus_fir=.19, greek_juniper=.14, black_pine=.075, turkey_oak=.017), under=dict(greek_juniper=.7, terebinth=.3), apart=7.5, floor="rock"),
    "black_sea": dict(tr="Karadeniz karışık ormanı", where="Kaçkar and Bolu, 400 to 1600 m", trees=dict(dead_spruce=.060, dead_oak=.007, oriental_beech=.29, oriental_spruce=.19, nordmann_fir=.13, sweet_chestnut=.08, hornbeam=.06, alder=.065, birch=.055, sycamore_maple=.03, silver_linden=.02, aspen=.014), under=dict(hazel=.55, rowan=.15, yew=.15, laurel=.15), apart=4.9, floor="moss"),
    "oak": dict(tr="Meşe ormanı", where="Istranca and inner Anatolia, 200 to 1300 m", trees=dict(dead_oak=.016, turkey_oak=.33, sessile_oak=.27, pedunculate_oak=.14, hornbeam=.12, field_maple=.07, silver_linden=.03, aspen=.024), under=dict(hazel=.4, field_maple=.3, judas_tree=.1, hornbeam=.2), apart=5.8, floor="leaves"),
    "river": dict(tr="Dere boyu", where="along rivers everywhere", trees=dict(dead_oak=.014, oriental_plane=.24, white_willow=.24, alder=.20, white_poplar=.14, ash=.10, elm=.08), under=dict(hazel=.4, fig=.3, oleaster=.3), apart=7.0, floor="grass"),
    "sweetgum": dict(tr="Sığla ormanı", where="Köyceğiz and Marmaris, 0 to 400 m", trees=dict(dead_oak=.010, sweetgum=.79, alder=.11, oriental_plane=.07, white_willow=.02), under=dict(laurel=.7, fig=.3), apart=5.0, floor="leaves"),
}
