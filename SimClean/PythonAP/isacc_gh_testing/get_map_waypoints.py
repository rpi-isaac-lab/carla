#!/usr/bin/env python
import faulthandler; faulthandler.enable()

import glob
import os
import sys

try:
    this_dir = os.path.dirname(os.path.abspath(__file__))
    sys.path.append(glob.glob('%s/../carla/dist/carla-*%d.%d-%s.egg' % (
        this_dir,
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass


import carla
import csv
import argparse
import random
import numpy
import numpy as np
import time
import pygame
import math

if sys.version_info >= (3, 0):

    from configparser import ConfigParser

else:

    from ConfigParser import RawConfigParser as ConfigParser

from pure_pursuit import PurePursuit,PurePursuitPlusPID



def get_actor_display_name(actor, truncate=250):
    name = ' '.join(actor.type_id.replace('_', '.').title().split('.')[1:])
    return (name[:truncate - 1] + u'\u2026') if len(name) > truncate else name

class Waypoint_Finder(object):
	# This class finds waypoint ids and state data
	# for the driven vehicle
	def __init__(self,world):
		self.world = world
		self.map=world.get_map()
		self.simulation_time = 0
		self._server_clock = pygame.time.Clock()

	

		


		

	
	def log_waypoints(self,filename,refresh_rate=60):# Refresh rate in Hz
		try:
			f = open(filename,"w+")
			f.write("w0 roadid,w0 s, lane id ")
			f.write("wloc X Position,wloc Y Position,wloc Z Position, wloc Pitch, wloc Roll, wloc Yaw,") 
			
			top_list = self.map.generate_waypoints(.1)
			for w0 in top_list:
					
				

					f.write("{},{},{},".format(w0.road_id,w0.s,w0.lane_id))
					f.write("{},{},{},".format(w0.transform.location.x,w0.transform.location.y,w0.transform.location.z))
					f.write("{},{},{}\n".format(w0.transform.rotation.pitch,w0.transform.rotation.roll,w0.transform.rotation.yaw))
					
					
					
		except KeyboardInterrupt:
			f.close()
		return 0
	

if __name__ == "__main__":
	argparser = argparse.ArgumentParser(
		description=__doc__)
	argparser.add_argument(
		'--host',
		metavar='H',
		default='127.0.0.1',
		help='IP of the host server (default: 127.0.0.1)')
	argparser.add_argument(
		'-p', '--port',
		metavar='P',
		default=2000,
		type=int,
		help='TCP port to listen to (default: 2000)')
	argparser.add_argument(
		'-t', '--trial',
		default=0,
		type=int,
		help='Trial Type')
	argparser.add_argument(
		'-d', '--id',
		default=0,
		type=int,
		help='Participent ID')
	argparser.add_argument(
		'-o', '--obstacles',
		default=False,
		type=bool,
		help='Obstacle presence (default on)')
	argparser.add_argument(
		'-op', '--obstacles_present',
		default=False,
		type=bool,
		help='Obstacle presence (default on)')
	args = argparser.parse_args()
	

  
	client = carla.Client(args.host, args.port)
	client.set_timeout(2.0)
	
	filename = "/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/MapTopology.txt"

	WP = Waypoint_Finder(client.get_world())
	WP.log_waypoints(filename)
