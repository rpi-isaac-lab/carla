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
		self.pp = PurePursuitPlusPID() #Uncomment for PID
		
		self.desired_speed = 20 # meters/second
		self.cornering_speed_mult = 5
	
		self.collision = None
		self.laneinvade = None
		pygame.init()
		pygame.joystick.init()
		self._joystick = pygame.joystick.Joystick(0)
		self._joystick.init()

		self._parser = ConfigParser()
		self._parser.read('wheel_config.ini')
		self._steer_idx = int(self._parser.get('G29 Racing Wheel', 'steering_wheel'))
		self._throttle_idx = int(
			self._parser.get('G29 Racing Wheel', 'throttle'))
		self._brake_idx = int(self._parser.get('G29 Racing Wheel', 'brake'))
		
		numAxes = self._joystick.get_numaxes()
		self.jsInputs = [float(self._joystick.get_axis(i)) for i in range(numAxes)]
		self.base_steer = self.jsInputs[self._steer_idx]

		self.obj = args.obstacles

		self.left_turn_signal = False
		self.right_turn_signal = False

		self.score = 0
		self.cooldowntim = time.time()
		self.parking = False	

		self.cone_x = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap0.txt",float,delimiter=',',usecols=0)
		self.cone_y = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap0.txt",float,delimiter=',',usecols=1)

		self.route_path = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route.csv",float,delimiter=",")
		self.route = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route.csv",float,delimiter=",")
		self.route_path2 = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route_path.csv",float,delimiter=",")
		self.x_route = self.route_path2[:,0]
		self.y_route = self.route_path2[:,1]

		self.cone_list = []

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

	def _on_collision(self,event):
		actor_type = get_actor_display_name(event.other_actor)
		self.collision = actor_type
		if time.time()-self.cooldowntim > 5:
			# self.ax1.scatter(self.car_pos_x,self.car_pos_y,5,'C1','*')
			# print("Ow")
			self.cooldowntim = time.time()
			self.score -= 10
		return actor_type
	
	def _on_invasion(self,event):
		lane_types = set(x.type for x in event.crossed_lane_markings)
		text = ['%r' % str(x).split()[-1] for x in lane_types]
		self.laneinvade = text

		return text
            
	def log_waypoints(self,filename,refresh_rate=60):# Refresh rate in Hz
		try:
			f = open(filename,"w+")
			f.write("time,Lap Count,")
			f.write("Lateral Position,Score,Lane Invasion, Collision Sensor,Lane Change,")
			f.write("Steering Angle,User Steering Angle,Controller Steering Angle,")
			f.write("Throttle,Brake,User Throttle,User Brake,Controller Accel,Controller Throttle,Controller Brake,")
			f.write("User X Position,User Y Position,User Z Position, User Pitch, User Roll, User Yaw,")
			f.write("User X velocity, User Y velocity, User Z velocity,Speed kmh,")
			f.write("wloc X Position,wloc Y Position,wloc Z Position, wloc Pitch, wRoll, wloc Yaw,") 
			f.write("X Center Ahead Near, Y Center Ahead Near, Center Ahead Angle Near,")
			f.write("X Center Ahead Far, Y Center Ahead Far, Center Ahead Angle Far,")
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

			Collision=collisionsensor.listen(lambda event: self._on_collision(event))
			

			while True:
				for event in pygame.event.get():
					if event.type == pygame.JOYBUTTONDOWN:
						if event.button == 5:
							self.left_turn_signal = True            
						elif event.button == 4:
							self.right_turn_signal = True

						if event.button == 0:
							self.parking = not self.parking

				curr_time = time.time()
				if curr_time-last_time >= 1/refresh_rate:

					last_time = curr_time
					self.last_time = curr_time
					t = vehicle.get_transform()
					v = vehicle.get_velocity()

					self.car_pos_x = t.location.x
					self.car_pos_y = t.location.y
					self.car_yaw = t.rotation.yaw

					#check
					self.speed = (3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2))/1.6

					self.user_steer, self.user_throttle, self.user_brake = self.joystick_control()
					a, self.auto_steer = self.pd_controller()
					self.auto_throttle = np.clip(a,0,1)
					self.auto_brake = np.clip(a,-1,0)

					self.vec_steer = vehicle.get_control().steer
					self.vec_throttle = vehicle.get_control().throttle
					self.vec_brake = vehicle.get_control().brake

					nwp = self.map.get_waypoint(vehicle.get_location(),project_to_road=True,lane_type=(carla.LaneType.Driving))
					wloc=nwp.transform #Get waypoint 3D location
					
					#try calculating with non-projected waypoint to fix 2cm discreate problem in data
					self.latdistance= math.sqrt((self.car_pos_x-wloc.location.x)**2+(self.car_pos_y-wloc.location.y)**2)
					

					if self.timer(curr_time):
						current_pos = vehicle.get_location()
						if current_pos.distance(self.lap_start.transform.location) < 10.0:
							self.lapcount += 1
							self.timing+=30
							self.pp.pure_pursuit.update_lapcount()

							#uncomment for cone locations update if needed
							# self.cone_x = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap"+str(self.lapcount)+".txt" ,float,delimiter=',',usecols=0)
							# self.cone_y = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap"+str(self.lapcount)+".txt" ,float,delimiter=',',usecols=1)
							
						Laneinvade=lanesensor.listen(lambda event: self._on_invasion(event))
					
					# # This recipe shows the current traffic rules affecting the vehicle. 
					# # Shows the current lane type and if a lane change can be done in the actual lane or the surrounding ones.

					# # ...
					
					try:
						# waypoint27 = self.world.get_map().get_waypoint(vehicle.get_location(),project_to_road=True, lane_type=(carla.LaneType.Driving))
						near_point = nwp.next(6.3)[0].transform.location
						self.near_point_x = near_point.x
						self.near_point_y = near_point.y	
						self.near_point_angle = np.arctan2(self.near_point_y-self.car_pos_y,self.near_point_x-self.car_pos_x)*180/np.pi - self.car_yaw
					except:
						self.near_point_x = None
						self.near_point_y = None
						self.near_point_angle = None
						
					try:
						# waypoint27 = self.world.get_map().get_waypoint(vehicle.get_location(),project_to_road=True, lane_type=(carla.LaneType.Driving))
						# wloc = waypoint27.get_left_lane().transform

						far_point = nwp.next(20)[0].transform.location
						self.far_point_x = far_point.x
						self.far_point_y = far_point.y
						self.far_point_angle = np.arctan2(self.far_point_y-self.car_pos_y,self.far_point_x-self.car_pos_x)*180/np.pi - self.car_yaw
						self.drove_far_point_angle.append(self.far_point_angle)
					except:
						self.far_point_x = None
						self.far_point_y = None
						

					try: #changed from world.get_location to vehicle.get_location and added a definition for speed_kmh which was not present here.
						w27 = self.world.get_map().get_waypoint(vehicle.get_location(),project_to_road=True, lane_type=(carla.LaneType.Driving))
						self.speed_kmh = (3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2))
						if str(w27.right_lane_marking.type) == 'Solid':
							self.score+=1/200.*self.speed_kmh/(1.6*40.)
						elif w27.is_junction:
							self.score+=1/200.*self.speed_kmh/(1.6*40.)
								# self.lane = 'Junction'

						else:
							self.score+=1/200.*self.speed_kmh/(1.6*40.)

					except:
						self.score *= 1.
					
					lane_change = 0
					if self.left_turn_signal:
						lane_change -= 1
					if self.right_turn_signal:
						lane_change += 1
					# try:
					# 	# print("Logger", self.vec_throttle, self.user_throttle, self.auto_throttle)
					# 	# print("Logger weight",round((self.user_steer-self.vec_steer)/(self.user_steer-self.auto_steer),2))
					# except:
					# 	cat=3
					f.write("{},{},".format(self.simulation_time,self.lapcount))
					f.write("{},{},{},{},{},".format(self.latdistance,self.score,self.laneinvade,self.collision,lane_change))
					f.write("{},{},{},".format(self.vec_steer,self.user_steer,self.auto_steer))
					f.write("{},{},{},{},{},{},{},".format(self.vec_throttle,self.vec_brake,self.user_throttle,self.user_brake,a,self.auto_throttle,self.auto_brake))
					f.write("{},{},{},{},{},{},".format(self.car_pos_x,self.car_pos_y,t.location.z,t.rotation.pitch,t.rotation.roll,self.car_yaw))
					f.write("{},{},{},{},".format(v.x,v.y,v.z,self.speed_kmh))
					f.write("{},{},{},{},{},{},".format(wloc.location.x,wloc.location.y,wloc.location.z,wloc.rotation.pitch,wloc.rotation.roll,wloc.rotation.yaw)) 
					f.write("{},{},{},".format(self.near_point_x,self.near_point_y,self.near_point_angle))
					f.write("{},{},{},".format(self.far_point_x,self.far_point_y,self.far_point_angle))
					f.write("{},{},{},{}\n".format(w27.road_id,w27.lane_id,w27.s,w27.is_junction))
					
					
					if self.laneinvade != None:
						self.laneinvade = None
					if self.collision != None:
						self.collision = None
					if self.right_turn_signal:
						self.right_turn_signal = False
					if self.left_turn_signal:
						self.left_turn_signal = False

				
		except KeyboardInterrupt:
			f.close()
		return 0
	
	def pd_controller(self):
		
		v = self.vehicle.get_velocity()
		map = self.world.get_map()
		speed_mps = (math.sqrt(v.x**2 + v.y**2 + v.z**2)) # Vehicle speed meters/sec
		current_time = time.time()
		delta_t = current_time-self.pd_prev_time
		waypoints = self.find_waypoints(self.vehicle,map,inclusive=10)
		
		a, steer = self.pp.get_control(waypoints,speed_mps,self.desired_speed,delta_t,self.obj,20,cornering_mult=self.cornering_speed_mult)
		# update the prev_time
		self.pd_prev_time = current_time
		
		return a, steer
	
	def joystick_control(self):
		K1 = 1.0  # 0.55
		deadzone = .05 # .035
		
		numAxes = self._joystick.get_numaxes()
		jsInputs = [float(self._joystick.get_axis(i)) for i in range(numAxes)]
		self.base_steer = jsInputs[self._steer_idx]
		
		base_steering = self.base_steer
		
		if abs(base_steering) < deadzone:
			steerCmd = 440.4*base_steering**3
		else:
			steerCmd = K1 * math.tan(1.1 * base_steering)

		K2 = 1.6  # 1.6
		throttleCmd = K2 + (2.05 * math.log10(-0.7 * jsInputs[self._throttle_idx] + 1.4) - 1.2) / 0.92
		if throttleCmd <= 0:
			throttleCmd = 0
		elif throttleCmd > 1:
			throttleCmd = 1

		brakeCmd = 1.6 + (2.05 * math.log10(-0.7 * jsInputs[self._brake_idx] + 1.4) - 1.2) / 0.92
		if brakeCmd <= 0:
			brakeCmd = 0
		elif brakeCmd > 1:
			brakeCmd = 1
		
		return steerCmd, throttleCmd, brakeCmd
	
	
	def find_waypoints(self,vehicle,map,number=200,max_dist=20,inclusive=None):
		# Find (number) waypoints from the vehicle forward along the map
		# If inclusive is not None, waypoints must be in list inclusive
		#This is currently creating a lot of lag, needs 200 waypoints to increase chances of finding one in the list already, but the searching is slow, could use improvement
		
		nwp = map.get_waypoint(vehicle.get_location(),project_to_road=True,lane_type=(carla.LaneType.Driving)) # Nearest waypoint to vehicle

		waypoints = [nwp]
		locations = np.zeros(shape=(number,4))
		locations[:,3] = 1
		road_ind = np.where(np.int16(self.route[:,0])==int(nwp.road_id))[0]
												
		lane_ind = road_ind[np.where(np.sign(self.route[road_ind,1])==np.sign(nwp.lane_id))[0]]
		# print()
		# print(nwp.road_id,nwp.lane_id)
		if len(lane_ind)<1:
				# print("Not currently on route", nwp.lane_id, nwp.road_id)
		
				#Off self.route
				d = np.sqrt((self.x_route-nwp.transform.location.x)**2+(self.y_route-nwp.transform.location.y)**2)
				clostet_point = np.where(d == np.min(d))[0][0]
				# print(d.shape,d.min())
				# print(self.x_route[clostet_point])
				clostet_point_loc = vehicle.get_location()
				# print(clostet_point_loc)
				clostet_point_loc.x = float(self.x_route[clostet_point])
				clostet_point_loc.y=float(self.y_route[clostet_point])
				# print(clostet_point_loc)
				
				
				nwp = map.get_waypoint(clostet_point_loc,project_to_road=True,lane_type=(carla.LaneType.Driving)) # Nearest waypoint to vehicle
				nwp = map.get_waypoint_xodr(int(self.route_path2[clostet_point,2]),int(self.route_path2[clostet_point,3]),self.route_path2[clostet_point,4])

				# print("nwp")

				road_ind = np.where(np.int16(self.route[:,0])==int(nwp.road_id))[0]
				# print("road_ind")
				lane_ind = road_ind[np.where(np.sign(self.route[road_ind,1])==np.sign(nwp.lane_id))[0]]
				# print("lane_ind")
		
		route_index = lane_ind[0]
		# print("route index",route_index)
								
								


		wps = nwp.next_until_lane_end(max_dist/number)
		for i in range(min(len(wps),number)):
						waypoint_next = wps[i]
						
						if self.route[route_index,2] < self.route[route_index,3]:
								if waypoint_next.s > self.route[route_index,3]:
										i-=1
										# print("Done with this segment (up)")
										break
						else:
								if waypoint_next.s < self.route[route_index,3]:
										i-=1
										# print("Done with this segment (down)")
										break
						carla_loc = waypoint_next.transform.location
						loc_4 = [carla_loc.x,carla_loc.y,carla_loc.z,1] 
						locations[i,:] = np.array(loc_4)
		i+=1
		i1=0

		if i < number:
						# print("Additional Segments")
						
						road_ind = np.where(np.int16(self.route[:,0])==int(nwp.road_id))[0]
												
						lane_ind = road_ind[np.where(np.sign(self.route[road_ind,1])==np.sign(nwp.lane_id))[0]]
												
						# print(nwp.road_id,road_ind)
						if len(lane_ind) > 0:
										route_index = (lane_ind[0]+1)%(np.size(self.route[:,0]))
										while i < number:
														nwp = map.get_waypoint_xodr(int(self.route[route_index,0]),int(self.route[route_index,1]),self.route[route_index,2])
														# print(int(self.route[route_index,0]),int(self.route[route_index,1]),self.route[route_index,2])
														try:
																		nwp.road_id
														except:
																		nwp = map.get_waypoint_xodr(int(self.route[route_index,0]),int(self.route[route_index,1]),self.route[route_index,2]-1)

														try:
																		wps = nwp.next_until_lane_end(max_dist/number)
														except:
																		wps = nwp.previous_until_lane_start(max_dist/number)
														j=i
														for j in range(i,min(len(wps)+i,number)):
																		waypoint_next = wps[j-i]
																		if self.route[route_index,2] < self.route[route_index,3]:
																				if waypoint_next.s > self.route[route_index,3]:
																						j-=1
																						break
																		else:
																				if waypoint_next.s < self.route[route_index,3]:
																						j-=1
																						break
																		carla_loc = waypoint_next.transform.location
																		loc_4 = [carla_loc.x,carla_loc.y,carla_loc.z,1] 
																		locations[j,:] = np.array(loc_4)
														i=j+1
														i1+=1
														# print(i)
														
														route_index = (route_index+1)%(np.size(self.route[:,0]))
														
						else:
																				
										
										# print("Off Route 2")
										delta_x = np.arctan2(locations[i-1,1]-locations[i-2,1],locations[i-1,0]-locations[i-2,0])
										extr_dist = max_dist-i*max_dist/number
										locations[i:,0] = np.linspace(0,extr_dist*np.cos(delta_x),number-i)+locations[i-1,0]
										locations[i:,1] = np.linspace(0,extr_dist*np.sin(delta_x),number-i)+locations[i-1,1]
										locations[i:,2] = locations[i-1,2]
										
						
						


		# Get vehicle matrix
		mat = np.array(vehicle.get_transform().get_inverse_matrix())
		# print(locations)
		waypoints = locations
		
		body_waypoints = np.zeros(shape=(len(waypoints),2))
		# Turn into 2d coords in car frame
		for i in range(len(waypoints)):
				waypoints[i] = mat@waypoints[i]
				temp = waypoints[i]/waypoints[i,3]
				body_waypoints[i] = temp[:2]
		
		return body_waypoints
    
    
	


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
	
	i = 1
	while True:
		filename = "ParticipantData/"+"T"+str(args.trial)+"/"+"P"+str(args.id)+"R" + str(i)+"Log.csv"
		try:
			f = open(filename,"r")
			f.close()
			i += 1
		except:
			break

	

	#Filename in format P{participant number}R{run_number}Log.csv
	filename = "/home/labstudent/carla/ParticipantData/"+"T"+str(args.trial)+"/"+"P"+str(args.id)+"R" + str(i)+"Log.csv"

	WP = Waypoint_Finder(client.get_world(),args)
	WP.log_waypoints(filename)
	# print('LOGGER IS CURRENTLY DISABLED IN FILE')
