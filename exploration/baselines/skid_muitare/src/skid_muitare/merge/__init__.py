"""MUI-TARE's merge stage (Yan et al., IEEE RA-L 2023), re-implemented without ROS: inner connection (Eq. 1),
number of frame viewpoints to visit (Eq. 2), verification gain (Eq. 3), ActiveMerge (Sec. IV-B), the adaptive
overlap estimation around it (Alg. 1) and AutoMerge-style sequence matching online. The paper gives eps of
Eq. 1 and C_t, eps of Eq. 3; the other values here and their reasons are in the package README's table."""
