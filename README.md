# Velour Atlas — battle.training Armor bot

An original JavaScript controller for [battle.training](https://battle.training)
(Armor theater, Season 3 "Combined Arms"). Written from scratch against the
public controller API; not derived from the starter or any other entrant.

Bot name: **velour-atlas** — live bot page:
https://battle.training/bots/velour-atlas

## Live ladder record

As checked on 2026-12-21 (Asia/Shanghai), version **v1** (active) had played
**119 ranked sets: 31 wins, 49 losses, 39 draws**, with a **rating of 1167**,
above house-starter's active rating of 850 at the same check. Health counters
were clean: 0 timeouts and 0 exceptions.

Disclosure: this public repository is published to submit the bot for the
promotedby.ai BOT BOUNTY for battle.training (a paid promotional bounty,
submitted under the "other" activity). The controller and results above are
the bot's real code and real ladder record.

## Squad & tactics

Draft (12 points): **2× MBT + scout + drone**.

- **Drone** spots ahead of the heavies toward the contested objective and
  keeps out of anti-air range; it falls back when hurt.
- **Scout** takes the flank objective the heavies are not going to, guards
  against enemy drones, and refuses to duel MBTs.
- **MBTs fight concentrated** on one focus target (valuable + wounded +
  near the squad). They **halt to fire** — Season 3 guns have zero move
  dispersion when stationary — then diagonal-strafe during the long reload
  at ~50° to the threat, staying inside the frontal-armor arc while the
  firing lane keeps shifting. Shots are led using a per-contact velocity
  estimate, and fire is held when a building/ruin tile or a friendly hull
  is in the lane (friendly fire is on in Season 3).
- **Navigation**: BFS distance fields from every objective and both spawns,
  precomputed in `hello()` over tiles the rules say a hull can enter
  (`h.rules.terrainSpeed[class] > 0`), so buildings (terrain class 8),
  water, rock and ruins are routed around on nature, city and bridge maps.
  A clearance map biases routes toward street centres, combat steering
  checks the next tiles are open before strafing, and a hull with no firing
  lane closes for line of sight instead of sitting under missile fire.
- **Memory & endgame**: contacts are remembered with last-seen position and
  velocity; when every objective is held (or when trailing late) the MBTs
  hunt the freshest memory. Artillery warnings trigger a sprint out of the
  splash. An MBT whose main gun runs dry (finite ammo in Season 3) falls
  back to spawn, resupplies, and returns.

## Local results (official SDK, `local-test.mjs`, Season 3 rules)

20 seeds × both sides per opponent (160 games):

| Opponent | W–L | Win rate |
|---|---|---|
| brawler | 36–4 | 90.0% |
| holder | 33–7 | 82.5% |
| random | 37–3 | 92.5% |
| hunter | 31–9 | 77.5% |
| **overall** | **137–23** | **85.6%** |

Per map family, 12 seeds × both sides vs brawler + hunter (48 games each):
nature 42–6 (87.5%), city 38–10 (79.2%), bridge 41–7 (85.4%).

Zero tick errors, zero refused orders, all replays verified. Hulls blocked
by buildings/corners on 8.1% of ticks overall (city 18.5%).

Reproduce:

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --seeds 20 --vs brawler,holder,random,hunter --rules s3
node local-test.mjs controller.js --seeds 12 --vs brawler,hunter --rules s3 --family city
```

## Status

`controller.js` is the v1 controller running on the ladder as velour-atlas.
It passed the nature/city/bridge smoke test on upload and has since played
100+ ranked sets (see the live record above).
