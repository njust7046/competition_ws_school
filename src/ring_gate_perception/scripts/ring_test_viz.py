#!/usr/bin/env python3
"""D435i 圆环检测 + ROS 可视化节点"""

import rospy, cv2, numpy as np, math, pyrealsense2 as rs
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

rospy.init_node("ring_viz_test")
bridge = CvBridge()

# publishers
pub_color = rospy.Publisher("/ring_test/color", Image, queue_size=1)
pub_mask  = rospy.Publisher("/ring_test/mask", Image, queue_size=1)
pub_debug = rospy.Publisher("/ring_test/debug", Image, queue_size=1)
pub_info  = rospy.Publisher("/ring_test/camera_info", CameraInfo, queue_size=1, latch=True)

# D435i
pipe = rs.pipeline()
cfg = rs.config()
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
profile = pipe.start(cfg)
s = profile.get_stream(rs.stream.color)
intr = s.as_video_stream_profile().get_intrinsics()

# publish camera_info once
ci = CameraInfo()
ci.header.frame_id = "camera_link"
ci.height, ci.width = 480, 640
ci.K = [intr.fx, 0, intr.ppx, 0, intr.fy, intr.ppy, 0, 0, 1]
ci.P = [intr.fx, 0, intr.ppx, 0, 0, intr.fy, intr.ppy, 0, 0, 0, 1, 0]
ci.distortion_model = "plumb_bob"
pub_info.publish(ci)
rospy.loginfo(f"camera_info published: fx={intr.fx:.1f} fy={intr.fy:.1f}")

# params
RING_DIAMETER_M = 1.0
BLACK_GRAY, BLACK_V = 70, 80

rospy.loginfo("warming up...")
for _ in range(30):
    pipe.wait_for_frames(15000)

rate = rospy.Rate(10)
rospy.loginfo("running ring detector, open RViz: rviz -d /tmp/ring_viz.rviz")

while not rospy.is_shutdown():
    frames = pipe.wait_for_frames(15000)
    color = np.asanyarray(frames.get_color_frame().get_data())

    # black_pair detection
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    _, _, vch = cv2.split(cv2.cvtColor(color, cv2.COLOR_BGR2HSV))
    mask = cv2.bitwise_or(cv2.inRange(gray,0,BLACK_GRAY), cv2.inRange(vch,0,BLACK_V))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(3,3)))

    cts, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    ells = []
    for c in cts:
        if len(c)<30 or abs(cv2.contourArea(c))<100: continue
        try: (u,v),(a,b),ang = cv2.fitEllipse(c)
        except: continue
        mj,mn = max(a,b),min(a,b)
        if mj>=45 and mj/max(mn,1e-3)<=2.8:
            ells.append({"e":((u,v),(a,b),ang),"mj":mj,"mn":mn,"c":(u,v)})

    dbg = color.copy()
    for e in ells:
        (u,v),(a,b),ang = e["e"]
        cv2.ellipse(dbg,(int(u),int(v)),(int(a/2),int(b/2)),ang,0,360,(0,255,255),1)

    best = None
    for o in ells:
        for i in ells:
            if o is i or o["mj"]<=i["mj"]: continue
            ar = 0.5*(o["mj"]/max(i["mj"],1e-3)+o["mn"]/max(i["mn"],1e-3))
            cd = math.hypot(o["c"][0]-i["c"][0],o["c"][1]-i["c"][1])
            if 1.12<=ar<=1.55 and cd<=0.12*i["mj"]:
                best = {"o":o,"i":i,"dist":intr.fx*RING_DIAMETER_M/i["mj"],"ratio":ar}

    if best:
        o,i = best["o"],best["i"]
        (ui,vi),(ai,bi),angi = i["e"]
        (uo,vo),(ao,bo),ango = o["e"]
        cv2.ellipse(dbg,(int(ui),int(vi)),(int(ai/2),int(bi/2)),angi,0,360,(0,255,0),2)
        cv2.ellipse(dbg,(int(uo),int(vo)),(int(ao/2),int(bo/2)),ango,0,360,(255,0,0),2)
        cv2.circle(dbg,(int(ui),int(vi)),5,(0,0,255),-1)
        cv2.putText(dbg,f"RING {best['dist']:.2f}m r={best['ratio']:.2f}",(10,30),
                    cv2.FONT_HERSHEY_SIMPLEX,0.7,(0,255,0),2)
    else:
        cv2.putText(dbg,f"NO RING  ellipses:{len(ells)}",(10,30),
                    cv2.FONT_HERSHEY_SIMPLEX,0.7,(0,0,255),2)

    h = rospy.Header(); h.stamp = rospy.Time.now(); h.frame_id = "camera_link"
    pub_color.publish(bridge.cv2_to_imgmsg(color, "bgr8"))
    pub_mask.publish(bridge.cv2_to_imgmsg(cv2.cvtColor(mask,cv2.COLOR_GRAY2BGR), "bgr8"))
    pub_debug.publish(bridge.cv2_to_imgmsg(dbg, "bgr8"))
    rate.sleep()
