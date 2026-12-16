#!/usr/bin/env python3
"""Destroy vehicles and walkers left in the running CARLA world (call before each run)."""
import carla
w = carla.Client('localhost', 2000).get_world()
left = [a for a in w.get_actors() if a.type_id.startswith(('vehicle.', 'walker.'))]
for a in left: print('destroy', a.id, a.type_id, a.attributes.get('role_name', ''))
for a in left: a.destroy()
print('CLEAN', len(left))
