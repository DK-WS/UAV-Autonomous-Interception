; Auto-generated. Do not edit!


(cl:in-package quadrotor_msgs-msg)


;//! \htmlinclude ImageTarget.msg.html

(cl:defclass <ImageTarget> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (pix_coord
    :reader pix_coord
    :initarg :pix_coord
    :type geometry_msgs-msg:Point
    :initform (cl:make-instance 'geometry_msgs-msg:Point)))
)

(cl:defclass ImageTarget (<ImageTarget>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <ImageTarget>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'ImageTarget)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name quadrotor_msgs-msg:<ImageTarget> is deprecated: use quadrotor_msgs-msg:ImageTarget instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <ImageTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader quadrotor_msgs-msg:header-val is deprecated.  Use quadrotor_msgs-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'pix_coord-val :lambda-list '(m))
(cl:defmethod pix_coord-val ((m <ImageTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader quadrotor_msgs-msg:pix_coord-val is deprecated.  Use quadrotor_msgs-msg:pix_coord instead.")
  (pix_coord m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <ImageTarget>) ostream)
  "Serializes a message object of type '<ImageTarget>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'pix_coord) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <ImageTarget>) istream)
  "Deserializes a message object of type '<ImageTarget>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'pix_coord) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<ImageTarget>)))
  "Returns string type for a message object of type '<ImageTarget>"
  "quadrotor_msgs/ImageTarget")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ImageTarget)))
  "Returns string type for a message object of type 'ImageTarget"
  "quadrotor_msgs/ImageTarget")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<ImageTarget>)))
  "Returns md5sum for a message object of type '<ImageTarget>"
  "5d168e821e85b2ca06e3e34fa3f443c6")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'ImageTarget)))
  "Returns md5sum for a message object of type 'ImageTarget"
  "5d168e821e85b2ca06e3e34fa3f443c6")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<ImageTarget>)))
  "Returns full string definition for message of type '<ImageTarget>"
  (cl:format cl:nil "Header header~%geometry_msgs/Point pix_coord~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'ImageTarget)))
  "Returns full string definition for message of type 'ImageTarget"
  (cl:format cl:nil "Header header~%geometry_msgs/Point pix_coord~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <ImageTarget>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'pix_coord))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <ImageTarget>))
  "Converts a ROS message object to a list"
  (cl:list 'ImageTarget
    (cl:cons ':header (header msg))
    (cl:cons ':pix_coord (pix_coord msg))
))
