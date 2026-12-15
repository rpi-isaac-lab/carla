import numpy as np

import matplotlib.pyplot as plt
import networkx as nx
import matplotlib.animation as animation
from matplotlib.gridspec import GridSpec
from matplotlib.collections import LineCollection

import pandas as pd

import math



route = np.load('/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route.npy')
# np.savetxt("route.csv", route, delimiter=",")

data = np.loadtxt('/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/MapTopology2.txt',float,delimiter=',',skiprows=1)

grl = pd.read_csv('/home/labstudent/carla/ParticipantData/T0/P31415R2Log.csv', header=0)

id_road = data[:,0]
s = data[:,1]
id_lane = data[:,2]
x = data[:,3]
y = data[:,4]


drove_x = np.float16(pd.to_numeric(grl['User X Position']))
drove_y = np.float16(pd.to_numeric(grl['User Y Position']))
# drove_s = np.float16(pd.to_numeric(grl['Path Distance']))
drove_yaw = np.float16(pd.to_numeric(grl[' User Yaw']))

drove_steer_human = np.float16(pd.to_numeric(grl['User Steering Angle']))
drove_steer_PP = np.float16(pd.to_numeric(grl['Controler Steering Angle']))
drove_steer_vec = np.float16(pd.to_numeric(grl['Steering Angle']))

drove_speed = np.float16(pd.to_numeric(grl['Speed kmh']))
drove_time = np.float16(pd.to_numeric(grl['time']))
drove_time=drove_time-drove_time[0]

while len(np.where(drove_steer_human==np.nan)[0])>0:
    ind = np.where(drove_steer_human==np.nan)[0]
    drove_steer_human[ind] = drove_steer_human[ind-1]

while len(np.where(drove_steer_PP==np.nan)[0])>0:
    ind = np.where(drove_steer_PP==np.nan)[0]
    drove_steer_PP[ind] = drove_steer_PP[ind-1]

drove_depart = np.float16(pd.to_numeric(grl['Lateral Position']))

drove_throttle_human = np.float16(pd.to_numeric(grl['User Throttle']))
drove_throttle_PP = np.clip(np.float16(pd.to_numeric(grl['Controller Throttle'])),.01,1)

drove_brake_human = np.float16(pd.to_numeric(grl['User Brake']))
drove_brake_PP = np.float16(pd.to_numeric(grl['Controller Brake']))

drove_brake_vec = np.float16(pd.to_numeric(grl['Throttle']))
drove_throttle_vec = np.clip(drove_brake_vec,0,1)
drove_brake_vec=-1*np.clip(drove_brake_vec,-1,-.01)

cone_pos = pd.read_csv('/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/cone_positions.csv', header=0)
cone_pos['Lap Count']=pd.to_numeric(cone_pos['Lap Count'], errors='coerce')
cone_pos['User X Position']=pd.to_numeric(cone_pos['User X Position'], errors='coerce')
cone_pos['User Y Position']=pd.to_numeric(cone_pos['User Y Position'], errors='coerce')
crl = cone_pos[cone_pos['Lap Count']==1]
cone_x = crl['User X Position']
cone_y = crl['User Y Position']

# Create new Figure with black background
# fig = plt.figure(figsize=(8, 8))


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


x_start = 146.56
y_start = -190.45
s_start = 1.31

# trialdata = np.loadtxt('/home/labstudent/carla/ParticipantData/T4/P314159R11Log.csv',dtype=str,delimiter=',', skiprows=1,max_rows=1703)

# ind = np.where(np.float64(trialdata[:,1]) == 1)[0]

# x = np.float64(trialdata[ind,2]) #wloc X Position
# y = np.float64(trialdata[ind,3]) #wloc X Position
# theta = np.deg2rad(np.float64(trialdata[ind,7])%360) #wloc Yaw

# xl = (trialdata[ind,9]) #wleft X Position
# yl = (trialdata[ind,10]) #wleft Y Position
# beta = np.deg2rad(np.float64(trialdata[ind,7])%360) #14 wleft Yaw

# xs = (trialdata[ind,16]) #wshoulder X Position
# ys = (trialdata[ind,17]) #wshoulder Y Position
# alpha = np.deg2rad(np.float64(trialdata[ind,7])%360) #21 wshoulder Yaw
# width = (trialdata[ind,22]) #wshoulder width

# ind = np.where(x<x_start)[0][-1]-2
# ind_start = np.where(x>x_start)[0][0]-2
# x=x[ind_start:ind]
# y=y[ind_start:ind]
# xl=xl[ind_start:ind]
# yl=yl[ind_start:ind]
# xs=xs[ind_start:ind]
# ys=ys[ind_start:ind]
# beta = beta[ind_start:ind]
# theta = theta[ind_start:ind]
# alpha=alpha[ind_start:ind]
# width=width[ind_start:ind]


# ds = np.zeros_like(x)
# ds[1:] = np.sqrt((x[1:]-x[:-1])**2+(y[1:]-y[:-1])**2)
# ds0 = np.sqrt((x[0]-x_start)**2+(y[0]-y_start)**2)
# s=np.ones_like(x)*(s_start-ds0)
# for i in range(1,ds.shape[0]):
#         s[i] = s[i-1]+ds[i]
        



# indl = np.where(xl!='None')[0]
# xl=xl[indl]
# yl=yl[indl]
# beta=beta[indl]
# s_l=s[indl]

# xl=np.float64(xl)
# yl=np.float64(yl)
# beta=(np.float64(beta))

# indr = np.where(x!='None')[0]
# x=x[indr]
# y=y[indr]
# theta = theta[indr]
# s_r=s[indr]

# x=np.float64(x)
# y=np.float64(y)
# theta=(np.float64(theta))

# inds = np.where(xs!='None')[0]
# xs=xs[inds]
# ys=ys[inds]
# alpha=alpha[inds]
# width=width[inds]
# s_s=s[inds]

# xs=np.float64(xs)
# ys=np.float64(ys)
# alpha=(np.float64(alpha))
# width=np.float64(width)

# s = np.linspace(23,s.max(),1000)

# theta_temp = np.interp(s_l,s_r,theta)


# ind = np.where((theta_temp-beta)%(6.24)>.1)[0]
# theta_temp[ind]=beta[ind]
# theta = np.interp(s_r,s_l,theta_temp)


# lane_center_right_x = (x)
# lane_center_left_x = (xl)
# curb_x = (xs-np.sin(alpha)*width/2)
# lane_divider_x = (x+np.sin(theta)*3.5/2)
# lane_marking_far_right_x = (x-np.sin(theta)*3.5/2)
# lane_marking_far_left_x = (xl+np.sin(beta)*3.5/2)

# lane_center_right_y = (y)
# lane_center_left_y = (yl)
# curb_y = (ys+np.cos(alpha)*width/2)
# lane_divider_y = (y-np.cos(theta)*3.5/2)
# lane_marking_far_right_y = (y+np.cos(theta)*3.5/2)
# lane_marking_far_left_y = (yl-np.cos(beta)*3.5/2)



# lane_center_right_x = np.interp(s,s_r,lane_center_right_x)
# lane_center_right_y = np.interp(s,s_r,lane_center_right_y)

# lane_center_left_x = np.interp(s,s_l,lane_center_left_x)
# lane_center_left_y = np.interp(s,s_l,lane_center_left_y)

# curb_x = np.interp(s,s_s,curb_x)
# curb_y = np.interp(s,s_s,curb_y)

# lane_divider_x = np.interp(s,s_r,lane_divider_x)
# lane_divider_y = np.interp(s,s_r,lane_divider_y)

# lane_marking_far_right_x = np.interp(s,s_r,lane_marking_far_right_x)
# lane_marking_far_right_y = np.interp(s,s_r,lane_marking_far_right_y)

# lane_marking_far_left_x = np.interp(s,s_l,lane_marking_far_left_x)
# lane_marking_far_left_y = np.interp(s,s_l,lane_marking_far_left_y)


# lane_center_right_x[0]=lane_center_right_x[-1]
# lane_center_right_y[0]=lane_center_right_y[-1]

# lane_center_left_x[0] = lane_center_left_x[-1]
# lane_center_left_y[0] = lane_center_left_y[-1]

# lane_divider_x[0] = lane_divider_x[-1]
# lane_divider_y[0] = lane_divider_y[-1]

# lane_marking_far_right_x[0] = lane_marking_far_right_x[-1]
# lane_marking_far_right_y[0] = lane_marking_far_right_y[-1]

# lane_marking_far_left_x[0] = lane_marking_far_left_x[-1]
# lane_marking_far_left_y[0] = lane_marking_far_left_y[-1]


def calc_sight_angle(d,wx,wy,s0,x0,y0,yaw0):   

    wx_near= np.interp(s0+d,s,wx)
    wy_near= np.interp(s0+d,s,wy)

    point_angle = np.atan2(wy_near-y0,wx_near-x0)

    point_distance = np.sqrt((wy_near-y0)**2+(wx_near-x0)**2)
    # print(point_angle,yaw0)
    return wx_near, wy_near, point_angle-yaw0*np.pi/180, point_distance



def format_axes(fig):
    for i, ax in enumerate(fig.axes):
        # ax.text(0.5, 0.5, "ax%d" % (i+1), va="center", ha="center")
        ax.tick_params(labelbottom=False, labelleft=False, )
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_aspect('equal')

def format_axes2():
    for ax in [ax10]:
        # ax.text(0.5, 0.5, "ax%d" % (i+1), va="center", ha="center")
        ax.tick_params(labelbottom=False)
        
        

fig = plt.figure(figsize = (7,6),layout="constrained")
# print(fig.figsize())
# fig.subplots_adjust(left=0.1, right=0.95, wspace=0.3)
gs = GridSpec(5, 6, figure=fig)


ax1 = fig.add_subplot(gs[:3, :2]) #Full Map
# identical to ax1 = plt.subplot(gs.new_subplotspec((0, 0), colspan=3))
# ax2 = fig.add_subplot(gs[3,0])
# ax3 = fig.add_subplot(gs[4,0])
# ax4 = fig.add_subplot(gs[3, 1])
ax2 = fig.add_subplot(gs[3, 0]) #Zoomed in Map
ax3 = fig.add_subplot(gs[3, 1]) #Zoomed in Map


ax6 = fig.add_subplot(gs[4,0])
ax7 = fig.add_subplot(gs[4,1])
ax8 = fig.add_subplot(gs[4,2])
ax9 = fig.add_subplot(gs[4,3])

ax4 = fig.add_subplot(gs[0, 2]) #Sight Angles
ax5 = fig.add_subplot(gs[0, 3]) #Sight Angles
ax4a = fig.add_subplot(gs[1, 2]) #Sight Angles
ax5a = fig.add_subplot(gs[1, 3]) #Sight Angles
ax4b = fig.add_subplot(gs[2, 2]) #Sight Angles
ax5b = fig.add_subplot(gs[2, 3]) #Sight Angles

format_axes(fig)

ax10 = fig.add_subplot(gs[0,4:])
ax10.set_xticks(np.arange(0, max(drove_time), 5.0))

ax11 = fig.add_subplot(gs[1,4:],sharex=ax10)
ax12 = fig.add_subplot(gs[2,4:],sharex=ax10)
ax13 = fig.add_subplot(gs[3,4:],sharex=ax10)
ax14 = fig.add_subplot(gs[4,4:],sharex=ax10)

# ax10.set_autoscale_on(True)

# fig.suptitle("GridSpec")

# Add a subplot with no frame
# ax = plt.subplot(frameon=False)



# ax5.set_axis_off()
# ax10.set_adjustable("datalim")


for ax in [ax1,ax2,ax3 ]:
    ax.add_collection(LineCollection(map_segments,color='gray'))
    ax.plot(x_route,y_route,'k',zorder=4)

for ax in [ax1,ax2,ax3 ,ax4,ax5,ax4a,ax5a,ax4b,ax5b]:
    ax.scatter(cone_x,cone_y,10,color='#FF6700',zorder=5)

# for ax in [ax4,ax5,ax4a,ax5a,ax4b,ax5b]:
#     ax.plot(curb_x,curb_y,'gray',linewidth = 2,zorder=5)
#     ax.plot(lane_divider_x,lane_divider_y,'w--',linewidth = 1,zorder=2)
#     ax.plot(lane_divider_x+(lane_marking_far_left_x-lane_marking_far_right_x),lane_divider_y+(lane_marking_far_left_y-lane_marking_far_right_y),'w--',linewidth = 1,zorder=2)

#     ax.fill(lane_marking_far_right_x,lane_marking_far_right_y,'w',zorder=1)
#     ax.fill(lane_marking_far_left_x+(lane_marking_far_left_x-lane_marking_far_right_x),lane_marking_far_left_y+(lane_marking_far_left_y-lane_marking_far_right_y),'k',zorder=0)

#     ax.plot(lane_marking_far_right_x,lane_marking_far_right_y,'k',linewidth = 2,zorder=0)
#     ax.plot(lane_marking_far_left_x,lane_marking_far_left_y,'w',linewidth = 1,zorder=0)
    
    # ax.plot(r_far*np.cos(theta_markings),r_far*np.sin(theta_markings),'k',linewidth = 2,zorder=0)

    # ax.plot(lane_center_left_x,lane_center_left_y,'gray',linewidth = .5,zorder=0)
    # ax.plot(lane_center_left_x,lane_center_left_y,'r',linewidth = 2,zorder=0)
# for ax in [ax4,ax5]:
#     ax.plot(lane_center_right_x,lane_center_right_y,'gray',linewidth = .5,zorder=0)

# for ax in [ax4a,ax5a]:
#     ax.plot(lane_center_left_x,lane_center_left_y,'gray',linewidth = .5,zorder=0)

# for ax in [ax4b,ax5b]:
#     ax.plot(lane_divider_x,lane_divider_y,'gray',linewidth = .5,zorder=0)


car_index = 0
car_list = []
car_list.append(ax1.scatter(drove_x[car_index],drove_y[car_index],5,color='r',zorder=6))
for ax in [ax2,ax3 ,ax4,ax5,ax4a,ax5a,ax4b,ax5b]:
    car_list.append(ax.scatter(drove_x[car_index],drove_y[car_index],10,color='r',zorder=6))

car_path_list = []
for ax in [ax1,ax2 ]:
    car_path_list.append(ax.plot(drove_x[:car_index],drove_y[:car_index],'b',zorder=5)[0])

car_forward_list = []
for ax in [ax1,ax3 ]:
    car_forward_list.append(ax.plot(drove_x[car_index:car_index+50],drove_y[car_index:car_index+50],'g',zorder=5)[0])

far_angle_center_right = []
near_angle_center_right = []

far_angle_center_left = []
near_angle_center_left = []

far_angle_center_div = []
near_angle_center_div = []


# wx_near, wy_near, near_angle, far_distance = calc_sight_angle(6.3,lane_center_right_x,lane_center_right_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
# wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_center_right_x,lane_center_right_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

# far_angle_center_right.append(far_angle*180/np.pi)
# near_angle_center_right.append(near_angle*180/np.pi)
# near_point = ax4.scatter(wx_near,wy_near,10,'C6',zorder=4)
# far_point = ax5.scatter(wx_far,wy_far,10,'C6',zorder=4)

# wx_near, wy_near, near_angle, near_distance = calc_sight_angle(6.3,lane_center_left_x,lane_center_left_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
# wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_center_left_x,lane_center_left_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

# far_angle_center_left.append(far_angle*180/np.pi)
# near_angle_center_left.append(near_angle*180/np.pi)
# near_point_a = ax4a.scatter(wx_near,wy_near,10,'C9',zorder=4)
# far_point_a = ax5a.scatter(wx_far,wy_far,10,'C9',zorder=4)


# wx_near, wy_near, near_angle, near_distance = calc_sight_angle(6.3,lane_divider_x,lane_divider_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
# wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_divider_x,lane_divider_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

# far_angle_center_div.append(far_angle*180/np.pi)
# near_angle_center_div.append(near_angle*180/np.pi)
# near_point_b = ax4b.scatter(wx_near,wy_near,10,'C4',zorder=4)
# far_point_b = ax5b.scatter(wx_far,wy_far,10,'C4',zorder=4)

ax1.set_ylim([y.max()+20,y.min()-20])
ax1.set_xlim([x.min()-20,x.max()+20])

for ax in [ax2,ax3 ,ax4,ax5,ax4a,ax5a,ax4b,ax5b]:
    ax.set_ylim([drove_y[car_index]+25,drove_y[car_index]-25])
    ax.set_xlim([drove_x[car_index]-25,drove_x[car_index]+25])

# ax.set_axis_off()

theta = np.linspace(0, 2*np.pi, 36)
theta1 = np.linspace(-np.pi/4, np.pi/4, 36)+np.pi/2
theta3= np.linspace(0, np.pi, 18)
theta2 = np.linspace(0, np.pi, 7)


ax6.plot(20 * np.cos(theta), 20 * np.sin(theta),'w',linewidth = 5,zorder=0)
ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-5,'k',linewidth = 5,zorder=0)
ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-15,'k',linewidth = 5,zorder=0)
ax6.plot(20 * np.cos(theta1), 20 * np.sin(theta1)-25,'k',linewidth = 5,zorder=0)

human_steer = ax6.plot([-22.5*np.sin(drove_steer_human[car_index]),-17.5*np.sin(drove_steer_human[car_index])],[22.5*np.cos(drove_steer_human[car_index])-5,17.5*np.cos(drove_steer_human[car_index])-5])[0]
ctrl_steer = ax6.plot([-22.5*np.sin(drove_steer_PP[car_index]),-17.5*np.sin(drove_steer_PP[car_index])],[22.5*np.cos(drove_steer_PP[car_index])-15,17.5*np.cos(drove_steer_PP[car_index])-15])[0]
vec_steer = ax6.plot([-22.5*np.sin(drove_steer_vec[car_index]),-17.5*np.sin(drove_steer_vec[car_index])],[22.5*np.cos(drove_steer_vec[car_index])-25,17.5*np.cos(drove_steer_vec[car_index])-25])[0]

ax8.fill(20 * np.cos(theta3), 20 * np.sin(theta3)-15,'k',zorder=0)
ax8.plot([20* np.cos(theta2),17.5* np.cos(theta2)],[20* np.sin(theta2)-15,17.5* np.sin(theta2)-15],'w',zorder=1)
ax8.plot([20* np.cos(theta2-np.pi/12),18.75* np.cos(theta2-np.pi/12)],[20* np.sin(theta2-np.pi/12)-15,18.75* np.sin(theta2-np.pi/12)-15],'w',zorder=1)

speed_needle = ax8.plot([0,20 * np.cos(np.pi*(1-drove_speed[car_index]/60))],[-15, 20 * np.sin(np.pi*(1-drove_speed[car_index]/60))-15],'r',zorder=3)[0]

# ax9.plot([0,0],[0,10],'k',zorder=0)
# near_angle_needle = ax9.plot([0,10*np.sin(near_angle)],[0,10*np.cos(near_angle)])[0]
# far_angle_needle = ax9.plot([0,10*np.sin(far_angle)],[0,10*np.cos(far_angle)])[0]
ax9.set_xlim([-7.5,7.5])

# pedal_containers = ax7.grouped_bar([[drove_throttle_human[car_index],drove_brake_human[car_index]], [drove_throttle_PP[car_index],drove_brake_PP[car_index]]],colors=['C0','C1'])
# ax7.grouped_bar([[1,1],[1,1]],fill=False)
# ax6.set_xlim([-20,20])
# ax6.set_aspect('auto')

steering_graph = []
steering_graph.append(ax10.plot(drove_time[:car_index+1],drove_steer_human[:car_index+1]*180/np.pi,'C0')[0])
steering_graph.append(ax10.plot(drove_time[:car_index+1],drove_steer_PP[:car_index+1]*180/np.pi,'C1')[0])
steering_graph.append(ax10.plot(drove_time[:car_index+1],drove_steer_vec[:car_index+1]*180/np.pi,'C2')[0])

ax10.set_xlim([0,10])
ax10.set_ylim([5*math.floor(np.nanmin(np.vstack((drove_steer_human,drove_steer_PP)))*180/np.pi/5),5*math.ceil(np.nanmax(np.vstack((drove_steer_human,drove_steer_PP)))*180/np.pi/5)])

throttle_graph = []
throttle_graph.append(ax11.plot(drove_time[:car_index+1],drove_throttle_human[:car_index+1],'C0',zorder=3)[0])
throttle_graph.append(ax11.plot(drove_time[:car_index+1],drove_throttle_PP[:car_index+1],'C1')[0])

drove_time_list = []
drove_time_list.append(drove_time[car_index])

# near_angle_graph = []
# near_angle_graph.append(ax12.plot(drove_time_list,near_angle_center_right,'C6')[0])
# near_angle_graph.append(ax12.plot(drove_time_list,near_angle_center_left,'C9')[0])
# # near_angle_graph.append(ax12.plot(drove_time_list,near_angle_center_div,'C4')[0])

# far_angle_graph = []
# far_angle_graph.append(ax13.plot(drove_time_list,far_angle_center_right,'C6')[0])
# far_angle_graph.append(ax13.plot(drove_time_list,far_angle_center_left,'C9')[0])
# far_angle_graph.append(ax13.plot(drove_time_list,far_angle_center_div,'C4')[0])

departure_line = (ax14.plot(drove_time[:car_index+1],drove_depart[:car_index+1],'C1')[0])


ax11.set_xlim([0,10])
ax11.set_ylim([-.05,1.05])
ax12.set_ylim([-45,45])
ax13.set_ylim([-45,45])

ax14.set_ylim([-1,1])


ax1.set_title("Town Map")
ax2.set_title("Path Driven")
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

def update(*args):
    global car_index
    global pedal_containers
    car_index = car_index + 20
    for car in car_list:
        car.set_offsets(np.stack([drove_x[car_index], drove_y[car_index]]).T)
    
    for car_path in car_path_list:
        car_path.set_xdata(drove_x[:car_index])
        car_path.set_ydata(drove_y[:car_index])

    for car_path in car_forward_list:
        car_path.set_xdata(drove_x[car_index:car_index+50])
        car_path.set_ydata(drove_y[car_index:car_index+50])

    for ax in [ax2,ax3 ,ax4,ax5,ax4a,ax5a,ax4b,ax5b]:
        ax.set_ylim([drove_y[car_index]+25,drove_y[car_index]-25])
        ax.set_xlim([drove_x[car_index]-25,drove_x[car_index]+25])
    
    # wx_near, wy_near, near_angle, far_distance = calc_sight_angle(6.3,lane_center_right_x,lane_center_right_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
    # wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_center_right_x,lane_center_right_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

    # far_angle_center_right.append(far_angle*180/np.pi)
    # near_angle_center_right.append(near_angle*180/np.pi)

    # near_point.set_offsets(np.stack([wx_near,wy_near]).T)
    # far_point.set_offsets(np.stack([wx_far,wy_far]).T)
    
    # near_angle_needle.set_xdata([0,-10*np.sin(near_angle)])
    # near_angle_needle.set_ydata([0,10*np.cos(near_angle)])
    
    # far_angle_needle.set_xdata([0,-10*np.sin(far_angle)])
    # far_angle_needle.set_ydata([0,10*np.cos(far_angle)])
    
    # wx_near, wy_near, near_angle, far_distance = calc_sight_angle(6.3,lane_center_left_x,lane_center_left_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
    # wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_center_left_x,lane_center_left_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

    # far_angle_center_left.append(far_angle*180/np.pi)
    # near_angle_center_left.append(near_angle*180/np.pi)

    # near_point_a.set_offsets(np.stack([wx_near,wy_near]).T)
    # far_point_a.set_offsets(np.stack([wx_far,wy_far]).T)
    
    # wx_near, wy_near, near_angle, far_distance = calc_sight_angle(6.3,lane_divider_x,lane_divider_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])
    # wx_far, wy_far, far_angle, far_distance = calc_sight_angle(20,lane_divider_x,lane_divider_y,drove_s[car_index],drove_x[car_index],drove_y[car_index],drove_yaw[car_index])

    # far_angle_center_div.append(far_angle*180/np.pi)
    # near_angle_center_div.append(near_angle*180/np.pi)

    # near_point_b.set_offsets(np.stack([wx_near,wy_near]).T)
    # far_point_b.set_offsets(np.stack([wx_far,wy_far]).T)
    
    drove_time_list.append(drove_time[car_index])

    human_steer.set_xdata([-22.5*np.sin(drove_steer_human[car_index]),-17.5*np.sin(drove_steer_human[car_index])])
    human_steer.set_ydata([22.5*np.cos(drove_steer_human[car_index])-5,17.5*np.cos(drove_steer_human[car_index])-5])
    
    ctrl_steer.set_xdata([-22.5*np.sin(drove_steer_PP[car_index]),-17.5*np.sin(drove_steer_PP[car_index])])
    ctrl_steer.set_ydata([22.5*np.cos(drove_steer_PP[car_index])-15,17.5*np.cos(drove_steer_PP[car_index])-15])
    
    vec_steer.set_xdata([-22.5*np.sin(drove_steer_vec[car_index]),-17.5*np.sin(drove_steer_vec[car_index])])
    vec_steer.set_ydata([22.5*np.cos(drove_steer_vec[car_index])-25,17.5*np.cos(drove_steer_vec[car_index])-25])
    
    # print(drove_steer_human[car_index])
    # pedal_containers.remove()

    # pedal_containers=ax7.grouped_bar([[drove_throttle_human[car_index],drove_brake_human[car_index]], [drove_throttle_PP[car_index],drove_brake_PP[car_index]]],colors=['C0','C1'])
    
    speed_needle.set_xdata([0,20 * np.cos(np.pi*(1-drove_speed[car_index]/60))])
    speed_needle.set_ydata([-15, 20 * np.sin(np.pi*(1-drove_speed[car_index]/60))-15])

    for steering_line in steering_graph:
        steering_line.set_xdata(drove_time[:car_index+1])
        
    for throttle_line in throttle_graph:
        throttle_line.set_xdata(drove_time[:car_index+1])

    # for near_angle_line in near_angle_graph:
    #     near_angle_line.set_xdata(drove_time_list)

    # for far_angle_line in far_angle_graph:
        # far_angle_line.set_xdata(drove_time_list)
    
    steering_graph[0].set_ydata(drove_steer_human[:car_index+1]*180/np.pi)
    steering_graph[1].set_ydata(drove_steer_PP[:car_index+1]*180/np.pi)
    steering_graph[2].set_ydata(drove_steer_vec[:car_index+1]*180/np.pi)
    
    throttle_graph[0].set_ydata(drove_throttle_human[:car_index+1])
    throttle_graph[1].set_ydata(drove_throttle_PP[:car_index+1])

    # near_angle_graph[0].set_ydata(near_angle_center_right)
    # near_angle_graph[1].set_ydata(near_angle_center_left)
    # near_angle_graph[2].set_ydata(near_angle_center_div)

    # far_angle_graph[0].set_ydata(far_angle_center_right)
    # far_angle_graph[1].set_ydata(far_angle_center_left)
    # far_angle_graph[2].set_ydata(far_angle_center_div)

    departure_line.set_xdata(drove_time[:car_index+1])
    departure_line.set_ydata(drove_depart[:car_index+1])

    
    ax10.set_xbound([max(0,drove_time[car_index]-10),max(10,drove_time[car_index])])

    # ax14.set_ybound([-.05,max(1,np.max(drove_depart[max(0,car_index-200):car_index+1]))])
    # Return modified artists
    return car


def layout_axes(fig):
    ax_pos =[]
    fig.canvas.draw()
    for i, ax in enumerate(fig.axes):
        # ax.text(0.5, 0.5, "ax%d" % (i+1), va="center", ha="center")
        ax_pos.append(ax.get_position())
        
    # print(ax_pos)
    # fig.set_layout_engine(None)
    for i, ax in enumerate(fig.axes):   
        ax.set_position(ax_pos[i])

# fig.subplots_adjust(left=left, right=right,bottom=bottom,top=top)
layout_axes(fig)
# layout_axes(fig)
# Bbox([[0.6564285714285715, 0.7472413793103448], [0.9000000000000001, 0.88]])]

# Construct the animation, using the update function as the animation director.
anim = animation.FuncAnimation(fig, update, frames=2000, interval=20,repeat=False,blit=False)
# plt.legend(legend_list)
# anim.save("Anim.gif")
plt.show()

