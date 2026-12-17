"""HiXRoN, a hierarchical framework for explaining the navigation of a robot.

An explanation is formed on four levels, one after the other:

* ``target``          -- what to explain: a failure, a deviation, or why a path is the best one, local or global
* ``timing``          -- when to explain: every time step, or when a human is detected, in need, or asks
* ``representation``  -- how to explain: visually, textually, verbally, expressively, or in a combination
* ``duration``        -- how long to explain: until the action is finished, the need fulfilled, or the dialogue over

``framework`` puts the levels together. They work on

* ``context``         -- the state of the robot, its navigation, the room and the people at one moment
* ``world``, ``ontology``, ``semantic_map``, ``geometry``, ``deviation`` -- the room and the routes
* ``alternatives``    -- other routes and other motions that the robot could have chosen
* ``need``, ``dialogue`` -- what people signal and say
* ``text``, ``layer`` -- the words and the picture of an explanation

and reach the robot and the people through

* ``node``, ``messages``, ``pausing``, ``speech``, ``interface`` -- ROS 2 nodes, topics and Nav2
"""
