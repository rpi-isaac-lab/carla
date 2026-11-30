import numpy as np

import matplotlib.pyplot as plt
import networkx as nx
import matplotlib.animation as animation

route = np.load('route.npy')
# np.savetxt("route.csv", route, delimiter=",")

data = np.loadtxt('MapTopology2.txt',float,delimiter=',',skiprows=1)
drove = np.loadtxt('Trial Logs/Group 4/P28R1Log.csv',str,delimiter=',',skiprows=1,max_rows = 33647)
headings = np.loadtxt('Trial Logs/Group 4/P28R1Log.csv',str,delimiter=',',max_rows=1)
print(headings)

id_road = data[:,0]
s = data[:,1]
id_lane = data[:,2]
x = data[:,3]
y = data[:,4]

# Create new Figure with black background
fig = plt.figure(figsize=(8, 8))

# Add a subplot with no frame
ax = plt.subplot(frameon=False)

ax.set_aspect('equal')


for road_id in np.unique(id_road):
    ind = np.where(id_road==road_id)
    
    s_r = s[ind]
    x_r=x[ind]
    y_r=y[ind]
    for lane_id in np.unique(id_lane[ind]):
        ind1 = np.where(id_lane[ind]==lane_id)[0]
        ax.plot(x_r[ind1],y_r[ind1],'gray')
ax.set_ylim([y.max()+5,y.min()-5])
ax.set_xlim([x.min()-5,x.max()+5])
ax.set_axis_off()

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
            sort_ind = np.argsort(s_r[ind_s0:ind_s1],descending=True)
            
                    
        
        x_r = x_r[ind1]
        y_r = y_r[ind1]
        x_r = x_r[ind_s0:ind_s1]
        y_r = y_r[ind_s0:ind_s1]
        x_route += list(y_r[sort_ind])
        y_route += list(y_r[sort_ind])
        # legend_list.append(path_list[i])
        ax.plot(x_r[sort_ind],y_r[sort_ind],'k',zorder=4)
        # plt.pause(1)


lap_count = np.int16(drove[:,1])
ind = np.where(lap_count == 1.)[0]
drove_x = np.float16(drove[ind,14])
drove_y = np.float16(drove[ind,15])
car_index = 0
car = ax.scatter(drove_x[car_index],drove_y[car_index])

def update(*args):
    global car_index
    car_index = car_index + 10
    
    car.set_offsets(np.stack([drove_x[car_index], drove_y[car_index]]).T)
    
    
    

    # Return modified artists
    return car

# Construct the animation, using the update function as the animation director.
anim = animation.FuncAnimation(fig, update, interval=10, save_count=100)
# plt.legend(legend_list)
plt.show()

