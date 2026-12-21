# Hilly world (2026-12-02): aksa_forest_hills

Advisor asked for noticeable hills (15-25 m). Generator options added (defaults reproduce the old worlds exactly):
`--hills COUNT RMIN RMAX`, `--hollows COUNT RMIN RMAX`, `--knolls COUNT RMIN RMAX STRENGTH`.
Command: `python3 tools/generate_forest_world.py --seed 39 --hill-height 20 --hollow-depth 8 --hills 8 70 120 --hollows 10 30 60 --knolls 35 13 26 1.0 --out worlds/aksa_forest_hills.sdf`
(5 humans, 8 animals, 3000 trees). Seed 39 was chosen from a scan so the take-off corridor (spawn toward WP0, 0-260 m)
is flat: 0.6 m max on the centreline, 4 m 20-40 m to the side. The first seed tried had a 15-20 m hill there.
Terrain: mountain 20 m in the north end, about 35 knolls (13-26 m radius), hollows to -8 m. Steepest slope about 20 deg.
Flight `hills2` (headless, 450 s scored, perception on): no failsafe, no crash; height above ground min 23.4 m, median 34.4 m
(ground under the track up to 17.4 m; altitude is fixed relative to spawn, trees up to 10 m); humans visits 16/17 (5/5),
animals 19/21 (8/8); 40 tracks, 0 false, all labelled correctly; position error median 1.07 m, p90 2.02 m;
perception 288 MiB, min available 1256 MiB. Earlier flight `hills1` was on a first version (single smooth hill,
same name, overwritten): 12/14, 18/19, 36 tracks 0 false, no failsafe.
NOT measured: coverage over the hills (closer ground means a narrower camera footprint). One flight, one seed.
