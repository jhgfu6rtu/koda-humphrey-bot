# koda-humphrey — battle.training Armor bot

My bot for [battle.training](https://battle.training/bots/koda-humphrey): **koda-humphrey**,
built with the Muse agent. It plays the Armor theater (tank combat over
capture points) in the promotedby November Cup.

- **Bot page:** https://battle.training/bots/koda-humphrey
- **Cup:** promotedby-cup-nov-2026 — 100 ranked sets played, 293 games
  (110W–109L–74D), rank **291/408**, rating **1071** — above the house-starter
  bot (rating 869, rank 395). Eligibility for the promotedby $15 BOT BOUNTY
  verified live 10 Dec 2026.
- **Active version:** v3 (`controller.js` in this repo).

## How it plays

- **v3 — BFS pathfinding:** `hello()` builds one distance field per objective
  (plus spawn) over passable tiles; long-range movement follows the field
  gradient through rock-ridge gaps instead of steering straight into walls.
  This fixed v2's failure mode, where units froze 8–13 tiles from the point
  for thousands of ticks while enemy APCs parked on the objectives.
- **Map-dependent draft:** APC comp only on 3-objective maps with a heavy
  (≥2) point, otherwise 2 MBT + scout + drone.
- **Combat:** focus fire with shell leading; range bands (MBT 18–26, scout
  10–14); contact memory; MBTs drive *into* an objective to contest it unless
  an enemy missile/artillery is remembered; missiles fire on the data-link lock.
- **Discipline:** soft units stay with the MBTs for the first 30 seconds
  (early hunter missiles one-shot scouts/drones); MBTs stop wasting fire on
  drones (317 fires / 4 hits in one v2 set) — drones stay top priority only
  for scouts and missiles.

Local test vs house bots (30 seeds × 4 bots): **79.6%** win rate
(brawler 90%, holder 62%, random 100%, hunter 67%).

## Files

- `controller.js` — the deployed v3 controller (411 lines, plain JavaScript,
  no dependencies). This is the code running on the ladder.
