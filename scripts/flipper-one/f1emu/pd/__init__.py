"""USB PD on the emulated cable, as a compliance tester sees it.

    trace = Trace(emu)           # needs M33MU_PD_TRACE=pd.trace
    mark = trace.mark()
    ...
    frames = trace.frames(mark)
    vif = Vif()                  # tests/flipper-one.vif.xml
    failures = Checker(vif, uut_role="source").run(trace.events(mark))

The trace (rp2350_trace.c) holds every frame on the CC wire with its bytes
and times, both ends' terminations and VBUS. Frame decodes the PD header and
payload; the functions below decode data objects and build the ones a test
sends; Vif reads the port's Vendor Info File; Checker runs the CTS common
checks (USB PD CTS Q4 2026, section 3.1) over a stretch of the trace. Times
are microseconds of emulated time, as in the trace.

One module per concern: messages (headers, data objects), timing, trace,
vif, checker, tester; all of it is here as f1emu.pd as well.
"""

from .messages import *  # noqa: F401,F403
from .timing import *  # noqa: F401,F403
from .trace import *  # noqa: F401,F403
from .vif import *  # noqa: F401,F403
from .checker import *  # noqa: F401,F403
from .tester import *  # noqa: F401,F403
