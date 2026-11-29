"""GPU trainer for portable UNITE brains on the R1 (131 observations / 28 role actions).

Everything here is simulation-only training code. The robot kit excludes every ``training`` directory
(``RobotControl/tools/robot_kit.py``), so nothing in this package can reach the Jetson.

    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.train --out logs/unite/r1_walk --iters 3000
    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.evaluate logs/unite/r1_walk

The rules it implements are ``PoPunkouterSoftware/docs/unite/RULES.md`` R6-R14 (interface, export guard) and
R35-R42 (real-Earth envelope, card, eval corners). Interface numbers come from the contract, never a literal.
"""
