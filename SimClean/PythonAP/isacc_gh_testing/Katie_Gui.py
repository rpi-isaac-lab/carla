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
			self.ax1.scatter(self.car_pos_x,self.car_pos_y,5,'C1','*')
			# print("Ow")
			self.cooldowntim = time.time()
			self.score -= 10
		return actor_type
	
	def _on_invasion(self,event):
		lane_types = set(x.type for x in event.crossed_lane_markings)
		text = ['%r' % str(x).split()[-1] for x in lane_types]
		self.laneinvade = text

		return text
            
	def log_waypoints(self,refresh_rate=60):# Refresh rate in Hz
		refresh_rate_plot=1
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
		last_time1 = 0
		start_time = time.time()
		plt_init = True
		Collision=collisionsensor.listen(lambda event: self._on_collision(event))

		self.drove_time = []
		self.drove_car_pos_x = []
		self.drove_car_pos_y = []

		self.drove_time1 = []
		self.drove_near_point_angle = []
		self.drove_far_point_angle = []
		self.drove_steer = [[],[],[]]
		self.drove_throttle = [[],[],[]]
		self.drove_lat_dis = []
		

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

				self.drove_time.append(self.last_time-start_time)
				self.drove_time1.append(self.last_time-start_time)
				self.drove_car_pos_x.append(self.car_pos_x)
				self.drove_car_pos_y.append(self.car_pos_y)

				self.speed = (3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2))/1.6

				self.user_steer, self.user_throttle, self.user_brake = self.joystick_control()
				a, self.auto_steer = self.pd_controller()
				self.auto_throttle = np.clip(a,0,1)
				self.auto_brake = np.clip(a,-1,0)

				self.vec_steer = vehicle.get_control().steer
				self.vec_throttle = vehicle.get_control().throttle
				self.vec_brake = vehicle.get_control().brake

				self.drove_steer[0].append(self.user_steer)
				self.drove_steer[1].append(self.auto_steer)
				self.drove_steer[2].append(self.vec_steer)

				self.drove_throttle[0].append(self.user_throttle+self.user_brake)
				self.drove_throttle[1].append(self.auto_throttle+self.auto_brake)
				self.drove_throttle[2].append(self.vec_throttle+self.vec_brake)


				nwp = self.map.get_waypoint(vehicle.get_location(),project_to_road=True,lane_type=(carla.LaneType.Driving))
				wloc=nwp.transform #Get waypoint 3D location
				
				self.latdistance= math.sqrt((self.car_pos_x-wloc.location.x)**2+(self.car_pos_y-wloc.location.y)**2)
				
				self.drove_lat_dis.append(self.latdistance)

				if self.timer(curr_time):
					current_pos = vehicle.get_location()
					if current_pos.distance(self.vehicle_spawn.transform.location) < 10.0:
						self.lapcount += 1
						self.timing+=30
						self.cone_x = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap"+str(self.lapcount)+".txt" ,float,delimiter=',',usecols=0)
						self.cone_y = np.loadtxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/ConeLap"+str(self.lapcount)+".txt" ,float,delimiter=',',usecols=1)

						for cone_scatter in self.cone_list:
							cone_scatter.set_offsets(np.stack([self.cone_x,self.cone_y]).T)
						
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
					self.drove_near_point_angle.append(self.near_point_angle)
				except:
					self.near_point_x = None
					self.near_point_y = None
					
				try:
					# waypoint27 = self.world.get_map().get_waypoint(vehicle.get_location(),project_to_road=True, lane_type=(carla.LaneType.Driving))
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


				
				
				if self.laneinvade != None:
					self.laneinvade = None
				if self.collision != None:
					self.collision = None
				if self.right_turn_signal:
					self.right_turn_signal = False
				if self.left_turn_signal:
					self.left_turn_signal = False

			if plt_init:
				self.plt_init()
				plt_init = False
			else:
				if curr_time-last_time1 >= 1/refresh_rate_plot:
					self.plt_update()
					last_time1 = curr_time

		return 0
	
	def plt_init(self):

		route = np.load('/home/labstudent/carla/PythonAPI/isacc_gh_testing/route.npy')
		# np.savetxt("route.csv", route, delimiter=",")

		data = np.loadtxt('/home/labstudent/carla/PythonAPI/isacc_gh_testing/MapTopology2.txt',float,delimiter=',',skiprows=1)

		id_road = data[:,0]
		s = data[:,1]
		id_lane = data[:,2]
		x = data[:,3]
		y = data[:,4]

		map_segments = []
		for road_id in np.unique(id_road):
				ind = np.where(id_road==road_id)
				
				s_r = s[ind]
				x_r=x[ind]
				y_r=y[ind]
				for lane_id in np.unique(id_lane[ind]):
						ind1 = np.where(id_lane[ind]==lane_id)[0]
						map_segments.append(np.vstack((x_r[ind1],y_r[ind1])).T)

		map_line_segments = LineCollection(map_segments,color='gray')


		x_route = []
		y_route = []
		# print(route[:,0].shape[0])
		legend_list = []
		for i in range(route[:,0].shape[0]):
				road_id = route[i,0]

				ind = np.where(id_road==road_id)
				
				
				s_r = s[ind]
				x_r=x[ind]
				y_r=y[ind]
				
				ind1 = np.where(id_lane[ind]==route[i,1])[0]
				s_r=s_r[ind1]
				# ax.plot(x_r[ind1],y_r[ind1],'r')
				if route[i-1,0] == route[i,0]:
						# print(path_list[i])
						if route[i-1,2] < route[i,2]:
								try:
										ind_s0 = np.where(s_r == s_r[np.where(s_r <= route[i-1,2])[0]].max())[0][0]
								except:
										ind_s0 = 0
								try:
										ind_s1 = np.where(s_r == s_r[np.where(s_r >= route[i,2])[0]].min())[0][0]
								except:
										ind_s1 = -1
								sort_ind = np.argsort(s_r[ind_s0:ind_s1])
						else:
						
								try:
										ind_s0 = np.where(s_r == s_r[np.where(s_r <= route[i,2])[0]].max())[0][0]
								except:
										ind_s0 = 0
								try:
										ind_s1 = np.where(s_r == s_r[np.where(s_r >= route[i-1,2])[0]].min())[0][0]
								except:
										ind_s1 = -1
								sort_ind = np.argsort(s_r[ind_s0:ind_s1])
								
												
						
						x_r = x_r[ind1]
						y_r = y_r[ind1]
						x_r = x_r[ind_s0:ind_s1]
						y_r = y_r[ind_s0:ind_s1]
						x_route += list(x_r[sort_ind])
						y_route += list(y_r[sort_ind])
						# legend_list.append(path_list[i])
						
						# plt.pause(1)

		plt.ion()
		fig = plt.figure(figsize = (7,6),layout="constrained")
		# print(fig.figsize())
		# fig.subplots_adjust(left=0.1, right=0.95, wspace=0.3)
		gs = GridSpec(5, 6, figure=fig)


		ax1 = fig.add_subplot(gs[:3, :2]) #Full Map
		# identical to ax1 = plt.subplot(gs.new_subplotspec((0, 0), colspan=3))
		ax2 = fig.add_subplot(gs[1, 2]) #Zoomed in Map
		ax3 = fig.add_subplot(gs[1, 3],sharex=ax2,sharey=ax2) #Zoomed in Map


		ax6 = fig.add_subplot(gs[3,0])
		ax7 = fig.add_subplot(gs[3,1])
		ax8 = fig.add_subplot(gs[3,2])
		ax9 = fig.add_subplot(gs[3,3])

		ax4 = fig.add_subplot(gs[2, 2],sharex=ax2,sharey=ax2) #Sight Angles
		ax5 = fig.add_subplot(gs[2, 3],sharex=ax2,sharey=ax2) #Sight Angles
		

		for i, ax in enumerate(fig.axes):
			# ax.text(0.5, 0.5, "ax%d" % (i+1), va="center", ha="center")
			ax.tick_params(labelbottom=False, labelleft=False, )
			ax.set_xticks([])
			ax.set_yticks([])
			ax.set_aspect('equal')

		ax10 = fig.add_subplot(gs[0,4:])
		# ax10.set_xticks(np.arange(0, max(drove_time), 5.0))
	
		ax11 = fig.add_subplot(gs[1,4:],sharex=ax10)
		ax12 = fig.add_subplot(gs[2,4:],sharex=ax10)
		ax13 = fig.add_subplot(gs[3,4:],sharex=ax10)
		ax14 = fig.add_subplot(gs[4,4:],sharex=ax10)

		self.ax1 = ax1

		for ax in [ax1,ax2,ax3 ,ax4,ax5]:
			ax.add_collection(LineCollection(map_segments,color='gray'))
			ax.plot(x_route,y_route,'k',zorder=4)
		
		self.cone_list = []
		for ax in [ax1,ax2,ax3 ,ax4,ax5]:
			self.cone_list.append(ax.scatter(self.cone_x,self.cone_y,10,color='#FF6700',zorder=5))


		car_index = 0
		self.car_list = []
		self.car_list.append(ax1.scatter(self.car_pos_x,self.car_pos_y,5,color='r',zorder=6))
		for ax in [ax2,ax3 ,ax4,ax5]:
				self.car_list.append(ax.scatter(self.car_pos_x,self.car_pos_y,10,color='r',zorder=6))

		self.car_path_list = []
		for ax in [ax1,ax2 ]:
				self.car_path_list.append(ax.plot(self.drove_car_pos_x,self.drove_car_pos_x,'b',zorder=5)[0])

		# pure_pursuit_locs = self.find_waypoints(self.vehicle,self.map,self.route_path)

		self.car_forward_list = []
		for ax in [ax1,ax3 ]:
				self.car_forward_list.append(ax.plot(self.pure_pursuit_locs[:,0],self.pure_pursuit_locs[:,1],'g',zorder=5)[0])
		
		self.near_point = ax4.scatter(self.near_point_x,self.near_point_y,10,'C6',zorder=4)
		self.far_point = ax5.scatter(self.far_point_x,self.far_point_x,10,'C6',zorder=4)

				
		theta = np.linspace(0, 2*np.pi, 36)
		theta1 = np.linspace(-np.pi/4, np.pi/4, 36)+np.pi/2
		theta3= np.linspace(0, np.pi, 18)
		theta2 = np.linspace(0, np.pi, 7)


		ax6.plot(20 * np.cos(theta), 20 * np.sin(theta),'w',linewidth = 5,zorder=0)
		ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-5,'k',linewidth = 5,zorder=0)
		ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-15,'k',linewidth = 5,zorder=0)
		ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-25,'k',linewidth = 5,zorder=0)

		self.human_steer = ax6.plot([-22.5*np.sin(self.user_steer),-17.5*np.sin(self.user_steer)],[22.5*np.cos(self.user_steer)-5,17.5*np.cos(self.user_steer)-5])[0]
		self.ctrl_steer = ax6.plot([-22.5*np.sin(self.auto_steer),-17.5*np.sin(self.auto_steer)],[22.5*np.cos(self.auto_steer)-15,17.5*np.cos(self.auto_steer)-15])[0]
		self.vechile_steer = ax6.plot([-22.5*np.sin(self.vec_steer),-17.5*np.sin(self.vec_steer)],[22.5*np.cos(self.vec_steer)-25,17.5*np.cos(self.vec_steer)-25])[0]

		ax8.fill(20 * np.cos(theta3), 20 * np.sin(theta3)-15,'k',zorder=0)
		ax8.plot([20* np.cos(theta2),17.5* np.cos(theta2)],[20* np.sin(theta2)-15,17.5* np.sin(theta2)-15],'w',zorder=1)
		ax8.plot([20* np.cos(theta2-np.pi/12),18.75* np.cos(theta2-np.pi/12)],[20* np.sin(theta2-np.pi/12)-15,18.75* np.sin(theta2-np.pi/12)-15],'w',zorder=1)

		self.speed_needle = ax8.plot([0,20 * np.cos(np.pi*(1-self.speed/60))],[-15, 20 * np.sin(np.pi*(1-self.speed/60))-15],'r',zorder=3)[0]

		ax9.plot([0,0],[0,10],'k',zorder=0)
		self.near_angle_needle = ax9.plot([0,10*np.sin(self.near_point_angle*np.pi/180)],[0,10*np.cos(self.near_point_angle*np.pi/180)])[0]
		self.far_angle_needle = ax9.plot([0,10*np.sin(self.far_point_angle*np.pi/180)],[0,10*np.cos(self.far_point_angle*np.pi/180)])[0]
		ax9.set_xlim([-7.5,7.5])

		self.pedal_containers = ax7.bar(range(6),[self.user_throttle, self.auto_throttle,self.vec_throttle,self.user_brake,self.auto_brake,self.vec_brake],color=['C0','C1','C2','C0','C1','C2'])
		ax7.bar(range(6),[1,1,1,1,1,1],fill=False)
		self.ax7 = ax7

		self.steering_graph = []
		self.steering_graph.append(ax10.plot(self.drove_time1,self.drove_steer[0],'C0')[0])
		self.steering_graph.append(ax10.plot(self.drove_time1,self.drove_steer[1],'C1')[0])
		self.steering_graph.append(ax10.plot(self.drove_time1,self.drove_steer[2],'C2')[0])

		ax10.set_xlim([0,10])
		ax10.set_ylim([-30,30])

		self.throttle_graph = []
		self.throttle_graph.append(ax11.plot(self.drove_time1,self.drove_throttle[0],'C0',zorder=5)[0])
		self.throttle_graph.append(ax11.plot(self.drove_time1,self.drove_throttle[1],'C1',zorder=4)[0])
		self.throttle_graph.append(ax11.plot(self.drove_time1,self.drove_throttle[2],'C2',zorder=3)[0])

		ax10.set_ylim([-.5,.5])
		ax11.set_ylim([-1,1])
		ax12.set_ylim([-45,45])
		ax13.set_ylim([-45,45])
		ax14.set_ylim([-2,2])

		self.ax10 = ax10

		self.near_angle_graph = (ax12.plot(self.drove_time1,self.drove_near_point_angle,'C1')[0])
		self.far_angle_graph = (ax13.plot(self.drove_time1,self.drove_far_point_angle,'C1')[0])
		self.departure_line = (ax14.plot(self.drove_time1,self.drove_lat_dis,'C1')[0])


		ax1.set_title("Town Map")
		ax2.set_title("Recent Past")
		ax3.set_title("Look-Ahead")

		ax4.set_title("Near Point")
		ax5.set_title("Far Point")

		ax6.set_title("Steering")
		ax7.set_title("Accel Pedals")
		ax8.set_title("Spedometer")
		ax9.set_title("Sight Angles")

		ax10.set_title("Steering")
		ax11.set_title("Throttle")
		ax12.set_title("Near Angle")
		ax13.set_title("Far Angle")
		ax14.set_title("Path Departure")

		ax1.set_ylim([y.max()+20,y.min()-20])
		ax1.set_xlim([x.min()-20,x.max()+20])

		ax2.set_ylim([self.car_pos_y+25,self.car_pos_y-25])
		ax2.set_xlim([self.car_pos_x-25,self.car_pos_x+25])

		

		self.ax2 = ax2
		# print("plot exists")
		plt.draw()
		plt.pause(1)

	def plt_update(self):
		try:
			for car in self.car_list:
				car.set_offsets(np.stack([self.car_pos_x,self.car_pos_y]).T)
			for proj in self.car_forward_list:
				proj.set_xdata(self.pure_pursuit_locs[:,0])
				proj.set_ydata(self.pure_pursuit_locs[:,1])
			

			for drove_path in self.car_path_list:
				drove_path.set_xdata(self.drove_car_pos_x)
				drove_path.set_ydata(self.drove_car_pos_y)
			
			self.near_point.set_offsets(np.stack([self.near_point_x,self.near_point_y]).T)
			self.far_point.set_offsets(np.stack([self.far_point_x,self.far_point_y]).T)

			self.human_steer.set_xdata([-22.5*np.sin(self.user_steer),-17.5*np.sin(self.user_steer)])
			self.human_steer.set_ydata([22.5*np.cos(self.user_steer)-5,17.5*np.cos(self.user_steer)-5])

			self.ctrl_steer.set_xdata([-22.5*np.sin(self.auto_steer),-17.5*np.sin(self.auto_steer)])
			self.ctrl_steer.set_ydata([22.5*np.cos(self.auto_steer)-15,17.5*np.cos(self.auto_steer)-15])

			self.vechile_steer.set_xdata([-22.5*np.sin(self.vec_steer),-17.5*np.sin(self.vec_steer)])
			self.vechile_steer.set_ydata([22.5*np.cos(self.vec_steer)-25,17.5*np.cos(self.vec_steer)-25])

			# print(drove_steer_human[car_index])
			self.pedal_containers.remove()

			self.pedal_containers = self.ax7.bar(range(6),[self.user_throttle, self.auto_throttle,self.vec_throttle,self.user_brake,self.auto_brake,self.vec_brake],color=['C0','C1','C2','C0','C1','C2'])

			self.speed_needle.set_xdata([0,20 * np.cos(np.pi*(1-self.speed/60))])
			self.speed_needle.set_ydata([-15, 20 * np.sin(np.pi*(1-self.speed/60))-15])

			self.near_angle_needle.set_xdata([0,-10*np.sin(self.near_point_angle*np.pi/180)])
			self.near_angle_needle.set_ydata([0,10*np.cos(self.near_point_angle*np.pi/180)])

			self.far_angle_needle.set_xdata([0,-10*np.sin(self.far_point_angle*np.pi/180)])
			self.far_angle_needle.set_ydata([0,10*np.cos(self.far_point_angle*np.pi/180)])

			self.steering_graph[0].set_xdata(self.drove_time1)
			self.steering_graph[1].set_xdata(self.drove_time1)
			self.steering_graph[2].set_xdata(self.drove_time1)

			self.throttle_graph[0].set_xdata(self.drove_time1)
			self.throttle_graph[1].set_xdata(self.drove_time1)
			self.throttle_graph[2].set_xdata(self.drove_time1)

			self.near_angle_graph.set_xdata(self.drove_time1)

			self.far_angle_graph.set_xdata(self.drove_time1)
			self.departure_line.set_xdata(self.drove_time1)
			
			self.steering_graph[0].set_ydata(self.drove_steer[0])
			self.steering_graph[1].set_ydata(self.drove_steer[1])
			self.steering_graph[2].set_ydata(self.drove_steer[2])

			self.throttle_graph[0].set_ydata(self.drove_throttle[0])
			self.throttle_graph[1].set_ydata(self.drove_throttle[1])
			self.throttle_graph[2].set_ydata(self.drove_throttle[2])

			self.near_angle_graph.set_ydata(self.drove_near_point_angle)

			self.far_angle_graph.set_ydata(self.drove_far_point_angle)
			self.departure_line.set_ydata(self.drove_lat_dis)

			self.ax2.set_ylim([self.car_pos_y+25,self.car_pos_y-25])
			self.ax2.set_xlim([self.car_pos_x-25,self.car_pos_x+25])

			self.ax10.set_xbound([max(0,self.drove_time1[-1]-10),max(10,self.drove_time1[-1])])


			plt.draw()
			plt.pause(.001)
		except:
			return
    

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
		
		return -steerCmd, throttleCmd, brakeCmd
	
	def find_waypoints(self,vehicle,map,number=200,max_dist=20,inclusive=None):
		# Find (number) waypoints from the vehicle forward along the map
		# If inclusive is not None, waypoints must be in list inclusive
		#This is currently creating a lot of lag, needs 200 waypoints to increase chances of finding one in the list already, but the searching is slow, could use improvement
		x_route = np.load('/home/labstudent/carla/PythonAPI/isacc_gh_testing/x_route.npy')
		y_route = np.load('/home/labstudent/carla/PythonAPI/isacc_gh_testing/y_route.npy')
		nwp = map.get_waypoint(vehicle.get_location(),project_to_road=True,lane_type=(carla.LaneType.Driving)) # Nearest waypoint to vehicle

		waypoints = [nwp]
		locations = np.zeros(shape=(number,4))
		locations[:,3] = 1
		if len(np.where(np.int16(self.route[:,0])==int(nwp.road_id))[0]) <1:
				#Offself.route
				d = np.sqrt((x_route-nwp.transform.location.x)**2+(y_route-nwp.transform.location.y)**2)
				clostet_point = np.where(d == np.min(d))[0][0]
				# print(x_route[clostet_point])
				clostet_point_loc = carla.Location(float(x_route[clostet_point]),float(y_route[clostet_point]),0)
				
				nwp = map.get_waypoint(clostet_point_loc,project_to_road=True,lane_type=(carla.LaneType.Driving)) # Nearest waypoint to vehicle

								
								


		wps = nwp.next_until_lane_end(max_dist/number)
		for i in range(min(len(wps),number)):
						waypoint_next = wps[i]
						carla_loc = waypoint_next.transform.location
						loc_4 = [carla_loc.x,carla_loc.y,carla_loc.z,1] 
						locations[i,:] = np.array(loc_4)
		i+=1
		i1=0

		if i < number:
						
						road_ind = np.where(np.int16(self.route[:,0])==int(nwp.road_id))[0]
						print(road_ind)
												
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
																		carla_loc = waypoint_next.transform.location
																		loc_4 = [carla_loc.x,carla_loc.y,carla_loc.z,1] 
																		locations[j,:] = np.array(loc_4)
														i=j+1
														i1+=1
														# print(i)
														
														route_index = (route_index+1)%(np.size(self.route[:,0]))
														
						else:
																				
										
										# print("Off Route")
										delta_x = np.arctan2(locations[i-1,1]-locations[i-2,1],locations[i-1,0]-locations[i-2,0])
										extr_dist = max_dist-i*max_dist/number
										locations[i:,0] = np.linspace(0,extr_dist*np.cos(delta_x),number-i)+locations[i-1,0]
										locations[i:,1] = np.linspace(0,extr_dist*np.sin(delta_x),number-i)+locations[i-1,1]
										locations[i:,2] = locations[i-1,2]
										
						
						


		# Get vehicle matrix
		mat = np.array(vehicle.get_transform().get_inverse_matrix())
		# print(locations)
		waypoints = locations
		# print(waypoints)
		self.pure_pursuit_locs = locations.copy()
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
	
	WP = Waypoint_Finder(client.get_world(),args)
	WP.log_waypoints()
