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

topology_file = os.path.join(this_dir,"..","Data") + '/MapTopology.txt'

topology = np.loadtxt(topology_file,delimiter=',', skiprows=1)

roads = np.unique(topology[:,0])
print(roads)