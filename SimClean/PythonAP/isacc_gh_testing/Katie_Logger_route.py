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

import map_config
import matplotlib.pyplot as plt
import networkx as nx
import matplotlib.animation as animation
from matplotlib.gridspec import GridSpec
from matplotlib.collections import LineCollection

def get_actor_display_name(actor, truncate=250):
    name = ' '.join(actor.type_id.replace('_', '.').title().split('.')[1:])
    return (name[:truncate - 1] + u'\u2026') if len(name) > truncate else name

class Waypoint_Finder(object):
	# This class finds waypoint ids and state data
	# for the driven vehicle
	def __init__(self,world,args):
		self.world = world
		self.map=world.get_map()
		self.simulation_time = 0
		self._server_clock = pygame.time.Clock()
		self.world.on_tick(self.on_tick)
		
		self.vehicle_spawn=self.map.get_waypoint_xodr(map_config.vehicle_spawn_roadid,map_config.vehicle_spawn_laneid,map_config.vehicle_spawn_S)
		self.lap_start=self.map.get_waypoint_xodr(map_config.lap_start_roadid,map_config.lap_start_laneid,map_config.lap_start_S)
		self.timing=0
		self.lapcount=0

		self.pd_prev_time = time.time()

		self.obj = args.obstacles

		self.left_turn_signal = False
		self.right_turn_signal = False

		self.score = 0
		self.cooldowntim = time.time()
		self.parking = False	


	def on_tick(self,timestamp):
		self._server_clock.tick()
		self.server_fps = self._server_clock.get_fps()
		self.frame = timestamp.frame
		self.simulation_time = timestamp.elapsed_seconds
		
	def timer(self,time):
		if time-self.timing>1:#Change to change the time between checks of being within the start zone
			self.timing=time
			return True
		else:
			return False

            
	def log_waypoints(self,filename,refresh_rate=60):# Refresh rate in Hz
		try:
			f = open(filename,"w+")
			f.write("time,")
			f.write("User X Position,User Y Position,User Z Position, User Pitch, User Roll, User Yaw,")
			f.write("wloc X Position,wloc Y Position,wloc Z Position, wloc Pitch, wRoll, wloc Yaw,") 
			f.write("Road id, Lane id, Road S, Junction\n")
			
			# Find the driver car
			vehicle = None
			collisionsensor = None
			lanesensor = None
			while vehicle == None or collisionsensor == None or lanesensor== None:
				actor_list = self.world.get_actors()
				for id in actor_list:
					try:
						if id.attributes["role_name"] == "hero":
							vehicle = id
							self.vehicle = id
						elif id.attributes["role_name"] == "collisionsensor":
							collisionsensor = id
						elif id.attributes["role_name"] == "lanesensor":
							lanesensor = id
						else:
							continue
					except:
						continue
			if vehicle is None and collisionsensor is None and lanesensor is None:
				return 1
			last_time = 0


			while True:
				

				curr_time = time.time()
				if curr_time-last_time >= 1/refresh_rate:

					last_time = curr_time
					self.last_time = curr_time
					t = vehicle.get_transform()

					self.car_pos_x = t.location.x
					self.car_pos_y = t.location.y
					self.car_yaw = t.rotation.yaw

					nwp = self.map.get_waypoint(vehicle.get_location(),project_to_road=True,lane_type=(carla.LaneType.Driving))
					wloc=nwp.transform #Get waypoint 3D location
					
						


					f.write("{},".format(self.simulation_time,))
					f.write("{},{},{},{},{},{},".format(self.car_pos_x,self.car_pos_y,t.location.z,t.rotation.pitch,t.rotation.roll,self.car_yaw))
					f.write("{},{},{},{},{},{},".format(wloc.location.x,wloc.location.y,wloc.location.z,wloc.rotation.pitch,wloc.rotation.roll,wloc.rotation.yaw)) 
					f.write("{},{},{},{}\n".format(nwp.road_id,nwp.lane_id,nwp.s,nwp.is_junction))
					
					

				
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
	
	#Input Participant Number in terminal
	# name = int(input("Enter your participant number:"))
	
	
	#load data array of all participant numbers and assosciated run counts
	#Currently only one run counter, different types could be different arrays or different enteries
	


	

	#Filename in format P{participant number}R{run_number}Log.csv
	filename = "/home/labstudent/carla/ParticipantData/T0/Katie_Logger_Route.csv"

	WP = Waypoint_Finder(client.get_world(),args)
	WP.log_waypoints(filename)

