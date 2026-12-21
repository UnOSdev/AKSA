# Polygon flight (2026-12-02): first flight with the polygon lawnmower

Polygon (NED x,y): 120,-140; 260,-100; 390,-130; 360,-20; 300,60; 380,140; 230,120; 150,150; 170,20
(hand-drawn looking, concave, 48,260 m2). Planner defaults: lane spacing 60 m, end margin 10 m,
corner clearance 15 m, acceptance radius 35 m. Headless flight, no perception, world aksa_forest,
`polygon_flight.sh irregular1 420 "<polygon>"`. The memory guard stopped it after about 400 s
(616 MiB available, memory stall 28%), after passes 1-5 had started; analysis uses the first 330 s.

Results (`irregular1.analysis.txt`, from the ULog with `analyze_polygon_flight.py`):
- Planned path: every leg inside the polygon, 39 offline tests pass (coverage >= 97% for 5 shapes).
- REAL track (EKF) after first entering the polygon: outside 13.8% of the time, worst 27.2 m
  outside, more than 5 m outside 7.9%, more than 10 m outside 5.2%. NOT "only inside the shape".
- Camera coverage of the polygon: 100% (any view), 97.2% (<= 20 deg off nadir) after 120 s.
- No failsafe.
- Where it leaves: overshoot at lane ends near sharp tips, and loops where a rotated pass starts
  with the plane heading the wrong way. `path_prediction.predict_path` reproduces this only
  partly: worst excursion predicted 15.3 m vs 21.8 m real (about 70%), outside share 6.3% vs 13.6%.
- Offline margin sweep (predicted, rectangle/L fine, triangle and U not): a larger end margin keeps
  easy shapes inside but costs coverage (rectangle 82% at 30 m margin); sharp tips (triangle) and
  narrow arms (U) are not fixed by margin alone.

## Flight 2 (irregular2): same polygon, turn-aware planner (simulate + repair + heading-aware start)
- Outside after entering: 7.4% of the time (flight 1: 13.8%); more than 10 m outside 3.7% (5.2%); worst 36.2 m (27.2 m).
- Coverage 100% any view, 95% (120 s) / 97.7% (300 s) within 20 deg of nadir.
- Pass 1 (planner predicted 10.6 m): real worst 6.9 m, so the model is conservative there.
- Passes whose plan was predicted 33.2 m with "0 waypoints pulled back" (repair found no improving move): real worst 36.2 m, 22-25 m. The prediction was right; the repair is what fails on these passes. Next: make repair work there.

## Round 3 (offline only, no flight): fixes for the rotated passes
Tried simulating from the real start/heading, an order that ignores the heading, and reversed order.
Predicted worst excursion per pass (irregular) went 11/35/3/28/11/7 m: no clear gain over flight 2's
(10.6/33/3/2/11/33), and triangle got worse. Reversed order can cut across concave shapes. All dropped,
planner stays as in flight 2. Cause of what is left: at a pass change the plane already points out of
the area at the tip, so the turn-around leaves it whatever the waypoints are.
