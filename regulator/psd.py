#!/usr/bin/env python
"""
Plots the regulator error and its power spectral density.

"""
from __future__ import division
import numpy as np
from scipy.interpolate import interp1d
from scipy.signal import welch
from matplotlib import pyplot

pyplot.rcParams["font.size"] = 16
pyplot.rcParams["axes.grid"] = True

################################################################################

class Signal:
    def __init__(self, name, root="./", rate=100):
        u = self._load(root + name + "_command.csv")
        x = self._load(root + name + "_response.csv")
        #pyplot.plot(x[:,1:]); pyplot.show(); quit()
        t0 = max(u[:,0].min(), x[:,0].min())
        tn = min(u[:,0].max(), x[:,0].max())
        self.time = np.arange(0, tn-t0, 1/rate, float)
        self.command = self._resample(u, self.time, t0)
        self.response = self._resample(x, self.time, t0)
        self.error = self.command - self.response
        self.psd = welch(self.error, fs=rate, nperseg=len(self.time)//4, axis=0)

    @staticmethod
    def _load(file):
        data = np.genfromtxt(file, delimiter=",", skip_header=1)
        data[:,0] *= 1e-9
        data[:,1:] *= (180/np.pi)
        return data

    @staticmethod
    def _resample(data, time, offset):
        return interp1d(data[:,0]-offset, data[:,1:], axis=0)(time)

################################################################################

original = Signal("12-05-2022/last")
plate = Signal("01-09-2023/longtail/2023-01-09-11-33-03")
shorty = Signal("01-09-2023/shorttail/2022-09-08-06-23-39")
shorty2 = Signal("01-09-2023/shorttail/2022-09-08-06-54-03")
tc = 8000

fig, axs = pyplot.subplots(2, 1, sharex=False, sharey=False)
axs[0].set_title("Angvel Error (deg/s)")
for i, l in enumerate("XY"):
    axs[i].set_ylabel(l)
    axs[i].plot(original.time[:tc], original.error[:tc,i], label="Original")
    axs[i].plot(plate.time[:tc], plate.error[:tc,i], label="Plate")
    axs[i].plot(shorty.time[:tc], shorty.error[:tc,i], label="Shorty")
    axs[i].plot(shorty2.time[:tc], shorty2.error[:tc,i], label="Shorty2")
axs[0].legend()
axs[-1].set_xlabel("Time (s)")

fig, axs = pyplot.subplots(3, 1, sharex=True, sharey=False)
axs[0].set_title("Angvel Error PSD")
for i, l in enumerate("XYZ"):
    axs[i].set_ylabel(l)
    axs[i].plot(original.psd[0], original.psd[1][:,i], label="Original")
    axs[i].plot(plate.psd[0], plate.psd[1][:,i], label="Plate")
    axs[i].plot(shorty.psd[0], shorty.psd[1][:,i], label="Shorty")
    axs[i].plot(shorty2.psd[0], shorty2.psd[1][:,i], label="Shorty2")
axs[0].legend()
axs[-1].set_xlabel("Frequency (Hz)")

print("Close figures to continue...")
pyplot.show()

################################################################################
