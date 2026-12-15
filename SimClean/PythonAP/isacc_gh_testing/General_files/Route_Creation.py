import numpy as np
import os
import sys
import glob
import matplotlib.pyplot as plt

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

topology_file = os.path.join(this_dir,"..","Data") + '/MapTopology.csv'
road_waypoints_file = os.path.join(this_dir,"..","Data") + '/RoadNetwork.csv'

topology = np.loadtxt(topology_file,delimiter=',', skiprows=1)
road_waypoints = np.loadtxt(road_waypoints_file,delimiter=',', skiprows=1,dtype=str)

#Drop all Junction Roads
ind = np.where(road_waypoints[:,-1] == 'False')[0]
road_waypoints = road_waypoints[ind,:-1]

unique_roads, unique_roads_ind = np.unique(road_waypoints[:,2],True)
unique_roads_ind = np.sort(unique_roads_ind)


road_ids = np.int8(road_waypoints[unique_roads_ind,2])
road_starts = np.float16(road_waypoints[unique_roads_ind,3])

road_ends = np.float16(road_waypoints[unique_roads_ind-1,3])
road_ends_last = road_ends[0]
road_ends[1:] = road_ends[:-1]
road_ends[-1] = road_ends[0]
road_dir = np.zeros_like(road_ids)
road_c = np.zeros_like(road_ids)

for i in range(len(road_ids)):
	try:
		road_dir[i] = (road_ends[i] - road_starts[i])/np.abs(road_ends[i] - road_starts[i])
		road_c[i] = (road_ends[i] + road_starts[i])/2
	except:
		continue

print(road_ids, road_dir)
w0 = topology[:,0]
w0 = w0.astype(int)
w1 = topology[:,8]
w1 = w1.astype(int)

w0_s = np.round(topology[:,1],2)
w1_s = np.round(topology[:,9],2)

w=np.hstack((w0,w1))
w_s=np.hstack((w0_s,w1_s))

w_a = np.vstack((w,w_s))
w_u = np.unique(w)


import networkx as nx
G = nx.Graph()

# road_lengths = []
for road in w_u:
	ind = np.where(w_a[0,:]==road)[0]
	# road_lengths.append(np.unique(w_a[1,:]))
	w_a_u = np.unique(w_a[1,ind])
	for j in w_a_u:
		node_name = str(road)+"_" + str(j)
		G.add_node(node_name)
	for j in range(len(w_a_u)-1):
		node_start = str(road)+"_" + str(w_a_u[j])
		node_end = str(road)+"_" + str(w_a_u[j+1])
		G.add_edge(node_start,node_end)
	node_start = str(road)+"_" + str(w_a_u[0])
	node_end = str(road)+"_" + str(w_a_u[-1])
	G.add_edge(str(road)+"_start",node_start)
	G.add_edge(str(road)+"_end",node_end)

w_top = np.vstack((w0,w0_s,w1,w1_s))
# print(topology[:,0])
for i in range(w_top.shape[1]):
	node_start = str(int(w_top[0,i]))+"_" + str(w_top[1,i])
	node_end = str(int(w_top[2,i]))+"_" + str(w_top[3,i])
	# print(node_start,node_end)
	G.add_edge(node_start,node_end)
	
# print(G['1_50.91'])
path = nx.shortest_path(G,"2_start","1_end")
print(path)
print(road_ids, road_starts, road_ends)
# for i in range(len(road_ids)):
# 	road = road_ids[i]
# 	ind_w0 = np.where(w0 == road)[0]
# 	ind_w1 = np.where(w1 == road)[0]
# 	w0_i = w0[ind_w0]
# 	w1_i = w1[ind_w1]

# 	w0_si = w0_s[ind_w0]
# 	w1_si = w1_s[ind_w1]
# 	if road_dir[i] == 1:
# 		indw0 = np.where(w0_si > road_c[i])[0]
# 		indw1 = np.where(w1_si > road_c[i])[0]
# 	elif road_dir[i] == -1:
# 		indw0 = np.where(w0_si < road_c[i])[0]
# 		indw1 = np.where(w1_si < road_c[i])[0]


