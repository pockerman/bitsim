"""bitsim.sensors: see help(bitsim.sensors) for what is in it."""

from ._bitsim import sensors as _module

globals().update({k: v for k, v in vars(_module).items() if not k.startswith("_")})
__doc__ = _module.__doc__
__all__ = [k for k in vars(_module) if not k.startswith("_")]
