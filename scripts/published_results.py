"""Published results on the Freiburg logs' relations (Kuemmerle et al. 2009, Eq. 4): the error of each relation, split
into translation (norm, m) and rotation (absolute, deg), averaged over all relations.

  [K09] Kuemmerle, Steder, Dornhege, Ruhnke, Grisetti, Stachniss, Kleiner: On Measuring the Accuracy of SLAM Algorithms,
        Autonomous Robots 27(4), 2009, Tables 1-2 (scan matching, RBPF with 50 particles, graph mapping; the latter two
        used scan matching to preprocess the odometry)
  [H16] Hess, Kohler, Rapp, Andor: Real-Time Loop Closure in 2D LIDAR SLAM, ICRA 2016, Table 1 (Cartographer, tuned per
        dataset; Graph FLIRT as quoted there)
"""

# published: (abs m mean, std, max m, abs deg mean, std, max deg). None: not given
PUB = {
    "aces": {"Scan matching [K09]": (0.173, 0.614, 4.869, 1.2, 1.5, 12.1), "RBPF 50 [K09]": (0.060, 0.049, 0.433, 1.2, 1.3, 7.9),
             "Graph mapping [K09]": (0.044, 0.044, 0.347, 0.4, 0.4, 3.5), "Cartographer [H16]": (0.0375, 0.0426, None, 0.373, 0.469, None)},
    "intel": {"Scan matching [K09]": (0.220, 0.296, 1.168, 1.7, 4.8, 4.5), "RBPF 50 [K09]": (0.070, 0.083, 0.698, 3.0, 5.3, 34.7),
              "Graph mapping [K09]": (0.031, 0.026, 0.229, 1.3, 4.7, 6.4), "Cartographer [H16]": (0.0229, 0.0239, None, 0.453, 1.335, None),
              "Graph FLIRT [via H16]": (0.02, 0.02, None, 0.3, 0.3, None)},
    "mit-killian": {"Scan matching [K09]": (1.651, 4.138, 19.467, 2.3, 4.5, 21.6), "RBPF 50 [K09]": (0.122, 0.3861, 2.5131, 0.8, 0.81, 7.41),
                    "Graph mapping [K09]": (0.050, 0.056, 0.765, 0.5, 0.5, 5.4), "Cartographer [H16]": (0.0395, 0.0488, None, 0.352, 0.353, None)},
    "mit-csail": {"Scan matching [K09]": (0.106, 0.325, 3.570, 1.4, 4.5, 26.3), "RBPF 50 [K09]": (0.049, 0.0491, 0.5081, 0.6, 1.21, 18.21),
                  "Graph mapping [K09]": (0.004, 0.009, 0.096, 0.05, 0.08, 0.8), "Cartographer [H16]": (0.0319, 0.0363, None, 0.369, 0.365, None)},
    "fr079": {"Scan matching [K09]": (0.258, 0.427, 2.280, 1.7, 2.1, 9.9), "RBPF 50 [K09]": (0.061, 0.0441, 0.8561, 0.6, 0.61, 6.41),
              "Graph mapping [K09]": (0.056, 0.042, 0.459, 0.6, 0.6, 5.4), "Cartographer [H16]": (0.0452, 0.0354, None, 0.538, 0.718, None),
              "Graph FLIRT [via H16]": (0.06, 0.09, None, 0.8, 1.1, None)},
}
