"""Création des correcteurs par leur nom (les réseaux sont importés seulement si demandés)."""

CONTROLLERS = ("open_loop", "lqr", "mpc", "imitation", "rl")


def make_controller(name, **kwargs):
    if name == "open_loop":
        from controllers.trim_hold import TrimHold
        return TrimHold()
    if name == "lqr":
        from controllers.lqr import LQR
        return LQR(**kwargs)
    if name == "mpc":
        from controllers.mpc import MPC
        return MPC(**kwargs)
    if name == "imitation":
        from controllers.imitation import ImitationController
        return ImitationController(**kwargs)
    if name == "rl":
        from controllers.rl import RLController
        return RLController(**kwargs)
    raise ValueError(f"Correcteur inconnu {name!r}, choisir parmi {CONTROLLERS}")
