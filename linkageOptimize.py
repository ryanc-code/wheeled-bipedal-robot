import numpy as np
from scipy.optimize import least_squares
import matplotlib.pyplot as plt
"""
geometry:
O =(0, 0)
O2 = (r1)
"""
def circle_intersection_point(self, cx1,cy1,cx2,cy2,r1,r2, branch=1):
    c1 = np.array([cx1, cy1])
    c2 = np.array([cx2, cy2])
    d = np.linalg.norm(c2 - c1)
    if ((d > r1 + r2) or d < abs(r1 - r2)):
        return False
    # Does the same thing as np.sqrt((cy2 - cy1)**2 + (cx2 - cx1)**2)
    u_hat = (c2 - c1) / d
    u_perp = np.array([-u_hat[1], u_hat[0]])
    a = (r1 ** 2 - r2 ** 2 + d ** 2)/(2*d)
    h = np.sqrt(r1 ** 2 - a ** 2)
    P = c1 + a * u_hat + branch * h * u_perp
    return P

class FourBar:
    def __init__(self, O1, O2, L1, L2, L3, L4, branch=1):
        """
        O1(actuated) and O2 are numpy.array([x, y]) that define the fixed points
        L1 is the crank length (O1 to C1)
        L2 is the rocker length (O2 to R1)
        L3 is the coupler length (R1 to C1)
        L4 is the extended length of L3 (R1 to the wheel point)
        branch: whether or not it uses the top or bottom of the wheel intersection points
        """ 
        self.O1 = O1
        self.O2 = O2
        self.L1, self.L2, self.L3, self.L4 = L1, L2, L3, L4
        self.branch = branch
    
    def _findC1(self, theta):
        return self.O1 + np.array([(np.cos(theta) * self.L1), (np.sin(theta) * self.L1)])

    def _findR1(self, C1):
        d = np.linalg.norm(C1 - self.O2)
        print("d ", d)
        print("c1 ", C1)
        if ((d > self.L2 + self.L3) or d < abs(self.L2 - self.L3)):
            return False
        # Does the same thing as np.sqrt((cy2 - cy1)**2 + (cx2 - cx1)**2)
        u_hat = (C1- self.O2) / d
        u_perp = np.array([-u_hat[1], u_hat[0]])
        a = (self.L2 ** 2 - self.L3 ** 2 + d ** 2)/(2*d)
        h = np.sqrt(self.L2 ** 2 - a ** 2)
        P = self.O2 + a * u_hat + self.branch * h * u_perp
        
        return P

    def fwd_kin(self, theta):
        C1 = self._findC1(theta)
        R1 = self._findR1(C1)
        if (R1.any() == False):
            return None
        u_hat = (C1 - R1)/np.linalg.norm(C1 - R1)
        W  = C1 + u_hat * self.L4
        return W


x_off = 6.2
y_off = 6.1
L1 = 17.5
L2 = 17.8
L3 = 4.6
L4 = 22.5 - L3
O1 = np.array([0, 0])
O2 = np.array([x_off, y_off])

linkage = FourBar(O1, O2, L1, L2, L3, L4)
print(linkage.fwd_kin(-np.pi/4))
