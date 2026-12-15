import numpy as np

import matplotlib.pyplot as plt
import networkx as nx


G = nx.read_gml("TopologyMap_w.gml")

road_waypoints_file = 'RoadNetwork.csv'

road_waypoints = np.loadtxt(road_waypoints_file,delimiter=',', skiprows=1,dtype=str)

#Drop all Junction Roads
ind = np.where(road_waypoints[:,-1] == 'FALSE')[0]
road_waypoints = road_waypoints[ind,:-1]
# road_waypoints = road_waypoints[278:3695+1]

waypoints_road_ids = np.int8(road_waypoints[:,2])
waypoints_lane_ids = np.int8(road_waypoints[:,3])
waypoints_road_S = np.float16(road_waypoints[:,4])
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
# print(waypoints_road_ids[waypoint_index])


#Grab list of unique roads
# unique_roads, unique_roads_ind = np.unique(waypoints_road_ids,True)
# plt.scatter(waypoints_time,waypoints_road_ids)
# unique_roads_ind = np.sort(unique_roads_ind)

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
        # print(road_ids[i], road_dir[i],road_ends[i],road_starts[i])

    except:
        continue



road_list = []
for i in range(len(road_ids)):
    if road_ids[i] == 69 and lane_ids[i]==-1:
        continue
    if int(road_dir[i]) == -1:
        road_list.append(["R"+str(road_ids[i])+"L"+str(lane_ids[i])+'end',"R"+str(road_ids[i])+"L"+str(lane_ids[i])+'start'])
    else:  
        road_list.append(["R"+str(road_ids[i])+"L"+str(lane_ids[i])+'start',"R"+str(road_ids[i])+"L"+str(lane_ids[i])+'end'])



path_list = []
for i in range(len(road_list)):
    start = road_list[i-1][1]
    end = road_list[i][0]

    path = nx.shortest_path(G, source=start, target=end)
    # print(start,end)
    path_list+=(path[1:-1])

# path_list

route = np.zeros((len(path_list),3))
for i,string in enumerate(path_list):
    route[i,0] = int(string[string.find("R")+1:string.find("L")])
    route[i,1] = int(string[string.find("L")+1:string.find("S")])
    
    route[i,2] = float(string[string.find("S")+1:])

# np.save('route',route)
path_list_array = np.array(path_list)
ind = np.where(path_list_array == path_list_array[0])[0][1]

route = route[1:ind+1,:]


route1 = route[np.int16(np.array(range(0,ind//2))*2)]

route2 = route[np.int16(np.array(range(0,ind//2))*2+1)]

route3 = np.hstack((route1,route2))
print(route1.shape,route2.shape,np.hstack((route1,route2)).shape)
np.savetxt("route.csv", route3[:,np.array([0,1,2,-1])], delimiter=",")


data = np.loadtxt('MapTopology2.txt',float,delimiter=',',skiprows=1)
drove = np.loadtxt('RoadNetwrok2_verify.csv',float,delimiter=',',skiprows=1)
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
ax.set_axis_off()

x_route = []
y_route = []
s_route = []
road_id_route = []
lane_id_route = []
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
            sort_ind = np.argsort(s_r[ind_s0:ind_s1],descending=True)
            
                    
        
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
        legend_list.append(path_list[i])
        ax.plot(x_r[sort_ind],y_r[sort_ind],'r',zorder=4)
        # plt.pause(1)
    
ax.plot(drove[:,1],drove[:,2],'b')
# plt.legend(legend_list)
plt.close()

route_path = np.array([x_route,y_route,road_id_route,lane_id_route,s_route])
print(route_path.shape)
np.savetxt("route_path.csv", route_path.T, delimiter=",")


'R37L-5'