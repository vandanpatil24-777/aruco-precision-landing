import cv2
import cv2.aruco as aruco
import numpy as np
import math
from pymavlink import mavutil
import time

# --- MAVLink Connection ---
print("Connecting to SITL...")
try:
    master = mavutil.mavlink_connection('udp:127.0.0.1:14551')
except:
    pass

# --- Controller Settings ---
KP_XY = 0.01          
KP_Z = 0.005          
MAX_VEL_XY = 1.0      
MAX_VEL_Z = 0.5       

def send_velocity_command(vx, vy, vz):
    try:
        master.mav.set_position_target_local_ned_send(
            0, master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, 0b0000111111000111, 
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0)
    except:
        pass

# --- Vision Tracker ---
cap = cv2.VideoCapture(0)
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_5X5_50)
parameters = aruco.DetectorParameters()

print("Starting Precision Landing Controller... Press 'q' to quit.")

while True:
    ret, frame = cap.read()
    if not ret: break

    height, width, _ = frame.shape
    center_x, center_y = width // 2, height // 2

    corners, ids, rejected = aruco.detectMarkers(frame, aruco_dict, parameters=parameters)

    # Draw crosshairs
    cv2.line(frame, (center_x - 10, center_y), (center_x + 10, center_y), (0, 255, 0), 2)
    cv2.line(frame, (center_x, center_y - 10), (center_x, center_y + 10), (0, 255, 0), 2)

    if ids is not None:
        aruco.drawDetectedMarkers(frame, corners, ids)
        
        target_idx = -1
        ids_flattened = ids.flatten()
        
        # Priority Logic: Always use the Small Marker (ID 1) if it's visible. 
        if 1 in ids_flattened:
            target_idx = np.where(ids_flattened == 1)[0][0]
            TARGET_MARKER_WIDTH = 150  
            cv2.putText(frame, "TRACKING: SMALL (ID 1)", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        elif 0 in ids_flattened:
            target_idx = np.where(ids_flattened == 0)[0][0]
            TARGET_MARKER_WIDTH = 300  
            cv2.putText(frame, "TRACKING: LARGE (ID 0)", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        if target_idx != -1:
            c = corners[target_idx][0]
            
            m_x = int(np.mean(c[:, 0]))
            m_y = int(np.mean(c[:, 1]))

            top_left = c[0]
            top_right = c[1]
            pixel_width = math.sqrt((top_right[0] - top_left[0])**2 + (top_right[1] - top_left[1])**2)

            error_x = m_x - center_x
            error_y = m_y - center_y
            error_z = TARGET_MARKER_WIDTH - pixel_width

            cmd_forward = np.clip(-error_y * KP_XY, -MAX_VEL_XY, MAX_VEL_XY)
            cmd_right = np.clip(error_x * KP_XY, -MAX_VEL_XY, MAX_VEL_XY)
            cmd_down = np.clip(error_z * KP_Z, -MAX_VEL_Z, MAX_VEL_Z)

            send_velocity_command(cmd_forward, cmd_right, cmd_down)

            cv2.line(frame, (center_x, center_y), (m_x, m_y), (255, 0, 0), 2)
            cv2.putText(frame, f"CMD Fwd: {cmd_forward:.2f} Right: {cmd_right:.2f} Down: {cmd_down:.2f}", (10, 60), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
        else:
            send_velocity_command(0, 0, 0)
            
    else:
        send_velocity_command(0, 0, 0)
        cv2.putText(frame, "MARKER LOST - STOPPING", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    cv2.imshow("Precision Landing Desk Rig", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()