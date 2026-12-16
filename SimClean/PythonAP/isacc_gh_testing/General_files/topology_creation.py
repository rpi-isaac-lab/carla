import numpy as np
import os
import sys
import glob
from math import floor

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

topology_file = os.path.join(this_dir,"..","Data") + '/MapTopology.txt'

data = np.loadtxt(topology_file,delimiter=',', skiprows=1)


id_road = data[:,0]
id_lane = data[:,2]
s = data[:,1]
x = data[:,3]
y = data[:,4]


id_list = []

for road_id in np.unique(id_road):
    ind = np.where(id_road==road_id)
    
    s_r = s[ind]
    x_r=x[ind]
    y_r=y[ind]
    for lane_id in np.unique(id_lane[ind]):
        ind1 = np.where(id_lane[ind]==lane_id)[0]
        s_l = s_r[ind1]
        x_l = x_r[ind1]
        y_l = y_r[ind1]
        s_min = np.where(s_l==s_l.min())[0][0]
        s_max = np.where(s_l==s_l.max())[0][0]
        
        id_list.append([road_id,lane_id,s_l.min(),s_l.max(),x_l[s_min],x_l[s_max],y_l[s_min],y_l[s_max]])
id_list = np.array(id_list)


    

data1 = data.copy()
node_list = []
node_list_1_str = []
for item in id_list:
    data1 = data.copy()
    road_id = item[0]
    lane_id = item[1]

    s_start = item[2]
    s_end = item[3]

    x_start = item[4]
    x_end = item[5]

    y_start = item[6]
    y_end = item[7]

    node_str1 = "R"+str(int(item[0]))+"L"+str(int(item[1]))+"S"+str(floor(item[2]))
    node_str2 = "R"+str(int(item[0]))+"L"+str(int(item[1]))+"S"+str(floor(item[3]))

    ind_road = np.where(data1[:,0]==road_id)[0]
    
    ind_lane = np.where(data1[:,2]==lane_id)[0]


    ind = np.intersect1d(ind_road,ind_lane)
    ind_all = np.where(data1[:,1])[0]

    ind = np.setdiff1d(ind_all,ind)
    # stop
    data1 = data1[ind]
    

    ra = np.sqrt((data1[:,3]-x_start)**2+(data1[:,4]-y_start)**2)
    rb = np.sqrt((data1[:,3]-x_end)**2+(data1[:,4]-y_end)**2)

    if ra.min() > 1:
        inda = np.where(ra == ra.min())[0]
        data1a= data1[inda]
        node_stra = "R"+str(int(data1a[0,0]))+"L"+str(int(data1a[0,2]))+"S"+str(floor((data1a[0,1])))
        node_list.append([node_str1,node_stra, ra.min()])
        node_list_1_str.append(node_str1+node_stra)
    else:
        inda = np.where(ra <= 1)[0]
        data1_f1= data1[inda]
        ra_f1= ra[inda]

        road_ids_f1 = np.unique(data1_f1[:,0])
        for roadid_f1 in road_ids_f1:
            ind_f1 = np.where(data1_f1[:,0]==roadid_f1)[0]
            ra_f2 = ra_f1[ind_f1]
            data1_f2 = data1_f1[ind_f1]

            inda = np.where(ra_f2 == ra_f2.min())[0]
            data1a= data1_f2[inda]
            node_stra = "R"+str(int(data1a[0,0]))+"L"+str(int(data1a[0,2]))+"S"+str(floor((data1a[0,1])))
            node_list.append([node_str1,node_stra, ra.min()])
            node_list_1_str.append(node_str1+node_stra)

    
    if rb.min() > 1:
        indb = np.where(rb == rb.min())[0]
        data1b= data1[indb]
        node_stra = "R"+str(int(data1b[0,0]))+"L"+str(int(data1b[0,2]))+"S"+str(floor((data1b[0,1])))
        node_list.append([node_str2,node_strb, rb.min()])
        node_list_1_str.append(node_str2+node_strb)
    else:
        indb = np.where(rb <= 1)[0]
        data1_f1= data1[indb]
        rb_f1= rb[indb]

        road_ids_f1 = np.unique(data1_f1[:,0])
        for roadid_f1 in road_ids_f1:
            ind_f1 = np.where(data1_f1[:,0]==roadid_f1)[0]
            rb_f2 = rb_f1[ind_f1]
            data1_f2 = data1_f1[ind_f1]

            indb = np.where(rb_f2 == rb_f2.min())[0]
            data1b= data1_f2[indb]
            node_strb = "R"+str(int(data1b[0,0]))+"L"+str(int(data1b[0,2]))+"S"+str(floor((data1b[0,1])))
            node_list.append([node_str2,node_strb, rb.min()])
            node_list_1_str.append(node_str2+node_strb)

    
    # node_list.append([node_str1,node_str2,np.sqrt((x_end-x_start)**2+(y_end-y_start)**2)])

    # node_list_1_str.append(node_str2+node_strb)
    node_list_1_str.append(node_str1+node_str2)

node_list_inv = []
for item in node_list:
    node_list_inv.append(item[0])
    node_list_inv.append(item[1])
node_list_inv = np.array(node_list_inv)
# print(node_list_inv)
node_list_inv = np.unique(node_list_inv)
# print(node_list_inv)



node_list_inv_split = []
node_list_split_ind1 = []
for item in node_list_inv:
    string = item
    node_list_inv_split.append([item[string.find("R")+1:string.find("S")],item[string.find("S")+1:]])
    node_list_split_ind1.append(item[string.find("R")+1:string.find("S")])

node_list_split_ind1 = np.array(node_list_split_ind1)
node_list_split_ind1 = np.unique(node_list_split_ind1)

node_list_inv_split = np.array(node_list_inv_split)

for rl_combo in node_list_split_ind1:
    ind = np.where(node_list_inv_split[:,0]==rl_combo)[0]
    for i in range(len(ind)-1):
        node_list.append([node_list_inv[ind[i]],node_list_inv[ind[i+1]], float(node_list_inv_split[ind[i+1],1])-float(node_list_inv_split[ind[i],1])])

node_list_1_str = []
for item in node_list:
    node_list_1_str.append(item[0]+item[1])

# node_list = node_list_copy.copy()
# node_list_1_str = node_list_1_str_copy.copy()
# print(node_list_1_str)

node_list_1_str_np = np.array(node_list_1_str)

node_list_1_str_sorted_ind = node_list_1_str_np.argsort()

node_list_1_str = (node_list_1_str_np[node_list_1_str_sorted_ind])

node_list_np = np.array(node_list)
node_list = (node_list_np[node_list_1_str_sorted_ind])



_, unq_ind = np.unique(node_list_1_str,True)

node_list = node_list[unq_ind]
node_list_1_str = node_list_1_str[unq_ind]
import networkx as nx
G = nx.Graph()
edges_list = []
for item in node_list:
    edges_list.append((str(item[0]),str(item[1]),float(item[2])))
# print(edges_list)
G.add_weighted_edges_from(edges_list)
edges_list = []
for item in id_list:
    node_str1 = "R"+str(int(item[0]))+"L"+str(int(item[1])) +"S"+str(floor(item[2]))
    node_str2 = "R"+str(int(item[0]))+"L"+str(int(item[1])) +"S"+str(floor(item[3]))
    node_str3 = "R"+str(int(item[0]))+"L"+str(int(item[1]))+"start"
    node_str4 = "R"+str(int(item[0]))+"L"+str(int(item[1])) +"end"
    edges_list.append((node_str1,node_str3,0))
    edges_list.append((node_str2,node_str4,0))
    
G.add_weighted_edges_from(edges_list)
nx.write_gml(G, this_dir+"/TopologyMap.gml")