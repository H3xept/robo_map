"""Simulated far ends of the robots, so that a developer can try the whole station with no robot online. The adapter of
each robot (arm.py, so101.py, polybot.py, gorino.py, lampos.py) stays the same; only the thing that it talks to changes: the
program over ssh, the Onboard Console or the lamp SDK. A robot with simulated = true talks to the module of this
package with its name, which answers like the real robot: its motions take time, report their progress and stop on a
stop.
"""
