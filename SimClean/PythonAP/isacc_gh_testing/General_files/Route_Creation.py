import numpy as np
import os
import sys
import glob
import matplotlib.pyplot as plt
import networkx as nx

try:
    this_dir = os.path.dirname(os.path.abspath(__file__))
    sys.path.append(glob.glob('%s/../carla/dist/carla-*%d.%d-%s.egg' % (
        this_dir,
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass


sys.path.append(os.path.join(this_dir,"..","Data"))

G = nx.read_gml(this_dir+"/TopologyMap.gml")

road_waypoints_file = "/home/labstudent/carla/ParticipantData/T0/Katie_Logger_Route.csv"

f1 = open(road_waypoints_file)
f2 = f1.read()
n = f2.count('\n')
f1.close()

road_waypoints = np.loadtxt(road_waypoints_file,delimiter=',', skiprows=1,dtype=str,max_rows=int(n-1))

#Drop all Junction Roads
ind = np.where(road_waypoints[:,-1] == 'False')[0]

road_waypoints = road_waypoints[ind]

waypoints_road_ids = np.int8(road_waypoints[:,-4])
waypoints_lane_ids = np.int8(road_waypoints[:,-3])
waypoints_road_S = np.float16(road_waypoints[:,-2])
waypoints_time = np.float16(road_waypoints[:,0])

waypoint_str = []
for i in range(waypoints_road_ids.size):
    waypoint_str.append("R"+str(waypoints_road_ids[i])+"L"+str(waypoints_lane_ids[i]))

waypoint_index = [0]
waypoint_index2 = [-1]
for i in range(1,len(waypoint_str)):
    if waypoint_str[i] != waypoint_str[i-1]:
        waypoint_index.append(i)
        waypoint_index2.append(i-1)

unique_roads_ind=waypoint_index

road_ids = waypoints_road_ids[unique_roads_ind]
lane_ids = waypoints_lane_ids[unique_roads_ind]
road_starts = waypoints_road_S[unique_roads_ind]

road_ends = waypoints_road_S[waypoint_index2]
road_ends_last = road_ends[0]
road_ends[:-1] = road_ends[1:]
road_ends[-1] = road_ends_last
road_dir = np.zeros_like(road_ids)

for i in range(len(road_ids)):
    try:
        road_dir[i] = (road_ends[i] - road_starts[i])/np.abs(road_ends[i] - road_starts[i])
        
    except:
        continue



road_list = []
for i in range(len(road_ids)):
    # if road_ids[i] == 69 and lane_ids[i]==-1:
    #     continue
    if int(road_dir[i]) == -1:
        road_list.append(["R"+str(road_ids[i])+"L"+str(lane_ids[i])+'end',"R"+str(road_ids[i])+"L"+str(lane_ids[i])+'start'])
    else:  
        road_list.append(["R"+str(road_ids[i])+"L"+str(lane_ids[i])+'start',"R"+str(road_ids[i])+"L"+str(lane_ids[i])+'end'])

print(road_list)

path_list = []
for i in range(1,len(road_list)):
    start = road_list[i-1][1]
    end = road_list[i][0]

    path = nx.shortest_path(G, source=start, target=end)
    # print(start,end)
    # print(path)
    # print()
    path_list+=(path[1:-1])

# path_list

route = np.zeros((len(path_list),3))
for i,string in enumerate(path_list):
    route[i,0] = int(string[string.find("R")+1:string.find("L")])
    route[i,1] = int(string[string.find("L")+1:string.find("S")])
    
    route[i,2] = float(string[string.find("S")+1:])

np.save('/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route.npy',route)

path_list_array = np.array(path_list)
ind = None
i=0
while ind == None:
	try:
		ind = np.where(path_list_array == path_list_array[i])[0][1]
	except:
		i+=1
    
print()
if path_list_array[0][:string.find("S")]!=path_list_array[1][:string.find("S")]:
	route = route[1+i:ind+1,:]
else:
	# ind = np.where(path_list_array == path_list_array[0])[0][2]
	route = route[i:ind,:]
# print(route)
  
# stop
ind-=i
route1 = route[np.int16(np.array(range(0,ind//2))*2)]

route2 = route[np.int16(np.array(range(0,ind//2))*2+1)]

route3 = np.hstack((route1,route2))
print(route1.shape,route2.shape,np.hstack((route1,route2)).shape)
np.savetxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route.csv", route3[:,np.array([0,1,2,-1])], delimiter=",")
# print(route3[:,np.array([0,1,2,-1])])

data = np.loadtxt('/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/MapTopology.txt',float,delimiter=',',skiprows=1)
# drove = np.loadtxt('RoadNetwrok2_verify.csv',float,delimiter=',',skiprows=1)
# headings = np.loadtxt('MapTopology2.txt',str,delimiter=',',max_rows=1)

id_road = data[:,0]
s = data[:,1]
id_lane = data[:,2]
x = data[:,3]
y = data[:,4]

fig, ax = plt.subplots()
ax.set_aspect('equal')


for road_id in np.unique(id_road):
    ind = np.where(id_road==road_id)
    
    s_r = s[ind]
    x_r=x[ind]
    y_r=y[ind]
    for lane_id in np.unique(id_lane[ind]):
        ind1 = np.where(id_lane[ind]==lane_id)[0]
        ax.plot(x_r[ind1],y_r[ind1],'k')
ax.set_ylim([y.max()+5,y.min()-5])
ax.set_xlim([x.min()-5,x.max()+5])
# ax.set_axis_off()

x_route = []
y_route = []
s_route = []
road_id_route = []
lane_id_route = []
# print(route[:,0].shape[0])
# legend_list = []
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
        s_r = s_r[ind_s0:ind_s1]
        x_route += list(x_r[sort_ind])
        y_route += list(y_r[sort_ind])
        s_route += list(s_r[sort_ind])
        road_id_route += list(np.ones_like(np.array(s_r[sort_ind]))*road_id)
        lane_id_route += list(np.ones_like(np.array(s_r[sort_ind]))*route[i,1])
        # legend_list.append(path_list[i])
        ax.plot(x_r[sort_ind],y_r[sort_ind],'r',zorder=4)
        # plt.pause(1)
    
ax.plot(np.float16(road_waypoints[:,7]),np.float16(road_waypoints[:,8]),'b',zorder = 0)
# plt.legend(legend_list)
plt.show()

route_path = np.array([x_route,y_route,road_id_route,lane_id_route,s_route])
# print(route_path.shape)
np.savetxt("/home/labstudent/carla/PythonAPI/isacc_gh_testing/Data/route_path.csv", route_path.T, delimiter=",")
