Read AGENTS.md.

Two things in it are easy to miss and expensive to get wrong:

- **No training here.** PoRobotTrain does not train or evaluate brains (owner decision 2026-12-03). All
  training and the certified evaluation live in `PoPunkouterSoftware` (`docs/unite/tools/unite_train.py`,
  `unite_eval.py`); brains come from there. This repo observes them on the virtual R1, diagnoses the real R1,
  moves parts heuristically on the stand and deploys a finished ONNX. Every brain it runs uses the
  131-observation / 28-action role-ordered interface (`RobotControl/configs/contract.py`); the authoritative
  rules are `PoPunkouterSoftware/docs/unite/RULES.md`.
- **Legacy policies are grandfathered.** The 23/7, 9/2, 6/1 and 83/24 interfaces listed in
  `agents/registry.json` stay runnable and are never migrated or promoted. Do not "fix" them, and do not
  reorder observations so an old brain fits a new loader.

If a creature has no contract in `PoPunkouterSoftware/docs/unite/creatures/`, stop and report it. Do not invent one.
