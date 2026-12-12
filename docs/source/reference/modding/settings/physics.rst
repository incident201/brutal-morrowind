Physics Settings
################

async num threads
-----------------

:Type:		integer
:Range:		>= -1
:Default:	-1

Jolt uses the same worker threads for actor movement, collision detection and rigid body simulation.
The main thread also processes jobs.

With automatic selection (-1), the physics update uses approximately half of the logical processors,
including the main thread, with up to seven workers. A value of 0 runs all physics on the main thread.
A positive number requests that many additional workers, subject to the available processor count.
The launcher exposes this setting as Background Physics Threads.

lineofsight keep inactive cache
-------------------------------

:Type:		integer
:Range:		>= -1
:Default:	0

The line of sight determines if 2 actors can see each other (without taking into account game mechanics such as invisibility or sneaking). It is used by some scripts (the getLOS function), by the AI (to determine if an actor should start combat or chase an opponent) and for functionalities such as greetings or turning NPC head toward an object.
This parameters determine for how long a cache of request should be kept warm.
A value of 0 means that the cache is kept only for the current frame, that is if a request is done 2 times in the same frame, the second request will be in cache.
Any value > 0 is the number of frames for which the values are kept in cache even if the results was not requested again.
If :ref:`async num threads` is 0, a value of 0 will be used.
If a request is not found in the cache, it is always fulfilled immediately.
