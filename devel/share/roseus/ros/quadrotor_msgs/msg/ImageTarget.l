;; Auto-generated. Do not edit!


(when (boundp 'quadrotor_msgs::ImageTarget)
  (if (not (find-package "QUADROTOR_MSGS"))
    (make-package "QUADROTOR_MSGS"))
  (shadow 'ImageTarget (find-package "QUADROTOR_MSGS")))
(unless (find-package "QUADROTOR_MSGS::IMAGETARGET")
  (make-package "QUADROTOR_MSGS::IMAGETARGET"))

(in-package "ROS")
;;//! \htmlinclude ImageTarget.msg.html
(if (not (find-package "GEOMETRY_MSGS"))
  (ros::roseus-add-msgs "geometry_msgs"))
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass quadrotor_msgs::ImageTarget
  :super ros::object
  :slots (_header _pix_coord ))

(defmethod quadrotor_msgs::ImageTarget
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:pix_coord __pix_coord) (instance geometry_msgs::Point :init))
    )
   (send-super :init)
   (setq _header __header)
   (setq _pix_coord __pix_coord)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:pix_coord
   (&rest __pix_coord)
   (if (keywordp (car __pix_coord))
       (send* _pix_coord __pix_coord)
     (progn
       (if __pix_coord (setq _pix_coord (car __pix_coord)))
       _pix_coord)))
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; geometry_msgs/Point _pix_coord
    (send _pix_coord :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; geometry_msgs/Point _pix_coord
       (send _pix_coord :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; geometry_msgs/Point _pix_coord
     (send _pix_coord :deserialize buf ptr-) (incf ptr- (send _pix_coord :serialization-length))
   ;;
   self)
  )

(setf (get quadrotor_msgs::ImageTarget :md5sum-) "5d168e821e85b2ca06e3e34fa3f443c6")
(setf (get quadrotor_msgs::ImageTarget :datatype-) "quadrotor_msgs/ImageTarget")
(setf (get quadrotor_msgs::ImageTarget :definition-)
      "Header header
geometry_msgs/Point pix_coord
================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z

")



(provide :quadrotor_msgs/ImageTarget "5d168e821e85b2ca06e3e34fa3f443c6")


