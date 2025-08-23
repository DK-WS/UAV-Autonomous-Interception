/****************************************************************************
** Meta object code from reading C++ file 'drone_control_panel.h'
**
** Created by: The Qt Meta Object Compiler version 67 (Qt 5.12.8)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "drone_control_rviz_plugin/drone_control_panel.h"
#include <QtCore/qbytearray.h>
#include <QtCore/qmetatype.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'drone_control_panel.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 67
#error "This file was generated using the moc from 5.12.8. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
struct qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel_t {
    QByteArrayData data[44];
    char stringdata0[752];
};
#define QT_MOC_LITERAL(idx, ofs, len) \
    Q_STATIC_BYTE_ARRAY_DATA_HEADER_INITIALIZER_WITH_OFFSET(len, \
    qptrdiff(offsetof(qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel_t, stringdata0) + ofs \
        - idx * sizeof(QByteArrayData)) \
    )
static const qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel_t qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel = {
    {
QT_MOC_LITERAL(0, 0, 44), // "drone_control_rviz_plugin::Dr..."
QT_MOC_LITERAL(1, 45, 16), // "onTakeoffClicked"
QT_MOC_LITERAL(2, 62, 0), // ""
QT_MOC_LITERAL(3, 63, 13), // "onLandClicked"
QT_MOC_LITERAL(4, 77, 18), // "onHoverModeClicked"
QT_MOC_LITERAL(5, 96, 22), // "onInterceptModeClicked"
QT_MOC_LITERAL(6, 119, 21), // "onPositionModeClicked"
QT_MOC_LITERAL(7, 141, 22), // "onEmergencyStopClicked"
QT_MOC_LITERAL(8, 164, 12), // "onArmClicked"
QT_MOC_LITERAL(9, 177, 15), // "onDisarmClicked"
QT_MOC_LITERAL(10, 193, 24), // "onClearTrajectoryClicked"
QT_MOC_LITERAL(11, 218, 23), // "onShowTrajectoryToggled"
QT_MOC_LITERAL(12, 242, 7), // "checked"
QT_MOC_LITERAL(13, 250, 22), // "onTakeoffHeightChanged"
QT_MOC_LITERAL(14, 273, 6), // "height"
QT_MOC_LITERAL(15, 280, 20), // "onHoverHeightChanged"
QT_MOC_LITERAL(16, 301, 23), // "onHoverPositionXChanged"
QT_MOC_LITERAL(17, 325, 1), // "x"
QT_MOC_LITERAL(18, 327, 23), // "onHoverPositionYChanged"
QT_MOC_LITERAL(19, 351, 1), // "y"
QT_MOC_LITERAL(20, 353, 17), // "onHoverYawChanged"
QT_MOC_LITERAL(21, 371, 3), // "yaw"
QT_MOC_LITERAL(22, 375, 13), // "onKpXyChanged"
QT_MOC_LITERAL(23, 389, 2), // "kp"
QT_MOC_LITERAL(24, 392, 12), // "onKpZChanged"
QT_MOC_LITERAL(25, 405, 14), // "onKpYawChanged"
QT_MOC_LITERAL(26, 420, 23), // "onTargetDistanceChanged"
QT_MOC_LITERAL(27, 444, 8), // "distance"
QT_MOC_LITERAL(28, 453, 20), // "onMaxVelocityChanged"
QT_MOC_LITERAL(29, 474, 8), // "velocity"
QT_MOC_LITERAL(30, 483, 25), // "onPositionVelocityChanged"
QT_MOC_LITERAL(31, 509, 22), // "onPixelDeadZoneChanged"
QT_MOC_LITERAL(32, 532, 4), // "zone"
QT_MOC_LITERAL(33, 537, 13), // "onKpVxChanged"
QT_MOC_LITERAL(34, 551, 13), // "onKpVyChanged"
QT_MOC_LITERAL(35, 565, 13), // "onKpVzChanged"
QT_MOC_LITERAL(36, 579, 18), // "onKpYawRateChanged"
QT_MOC_LITERAL(37, 598, 27), // "onVelGainMaxVelocityChanged"
QT_MOC_LITERAL(38, 626, 32), // "onVelGainPositionVelocityChanged"
QT_MOC_LITERAL(39, 659, 30), // "onVelGainTargetDistanceChanged"
QT_MOC_LITERAL(40, 690, 12), // "updateStatus"
QT_MOC_LITERAL(41, 703, 9), // "updateFSM"
QT_MOC_LITERAL(42, 713, 21), // "publishControlCommand"
QT_MOC_LITERAL(43, 735, 16) // "updateTrajectory"

    },
    "drone_control_rviz_plugin::DroneControlPanel\0"
    "onTakeoffClicked\0\0onLandClicked\0"
    "onHoverModeClicked\0onInterceptModeClicked\0"
    "onPositionModeClicked\0onEmergencyStopClicked\0"
    "onArmClicked\0onDisarmClicked\0"
    "onClearTrajectoryClicked\0"
    "onShowTrajectoryToggled\0checked\0"
    "onTakeoffHeightChanged\0height\0"
    "onHoverHeightChanged\0onHoverPositionXChanged\0"
    "x\0onHoverPositionYChanged\0y\0"
    "onHoverYawChanged\0yaw\0onKpXyChanged\0"
    "kp\0onKpZChanged\0onKpYawChanged\0"
    "onTargetDistanceChanged\0distance\0"
    "onMaxVelocityChanged\0velocity\0"
    "onPositionVelocityChanged\0"
    "onPixelDeadZoneChanged\0zone\0onKpVxChanged\0"
    "onKpVyChanged\0onKpVzChanged\0"
    "onKpYawRateChanged\0onVelGainMaxVelocityChanged\0"
    "onVelGainPositionVelocityChanged\0"
    "onVelGainTargetDistanceChanged\0"
    "updateStatus\0updateFSM\0publishControlCommand\0"
    "updateTrajectory"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_drone_control_rviz_plugin__DroneControlPanel[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
      33,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags
       1,    0,  179,    2, 0x0a /* Public */,
       3,    0,  180,    2, 0x0a /* Public */,
       4,    0,  181,    2, 0x0a /* Public */,
       5,    0,  182,    2, 0x0a /* Public */,
       6,    0,  183,    2, 0x0a /* Public */,
       7,    0,  184,    2, 0x0a /* Public */,
       8,    0,  185,    2, 0x0a /* Public */,
       9,    0,  186,    2, 0x0a /* Public */,
      10,    0,  187,    2, 0x0a /* Public */,
      11,    1,  188,    2, 0x0a /* Public */,
      13,    1,  191,    2, 0x0a /* Public */,
      15,    1,  194,    2, 0x0a /* Public */,
      16,    1,  197,    2, 0x0a /* Public */,
      18,    1,  200,    2, 0x0a /* Public */,
      20,    1,  203,    2, 0x0a /* Public */,
      22,    1,  206,    2, 0x0a /* Public */,
      24,    1,  209,    2, 0x0a /* Public */,
      25,    1,  212,    2, 0x0a /* Public */,
      26,    1,  215,    2, 0x0a /* Public */,
      28,    1,  218,    2, 0x0a /* Public */,
      30,    1,  221,    2, 0x0a /* Public */,
      31,    1,  224,    2, 0x0a /* Public */,
      33,    1,  227,    2, 0x0a /* Public */,
      34,    1,  230,    2, 0x0a /* Public */,
      35,    1,  233,    2, 0x0a /* Public */,
      36,    1,  236,    2, 0x0a /* Public */,
      37,    1,  239,    2, 0x0a /* Public */,
      38,    1,  242,    2, 0x0a /* Public */,
      39,    1,  245,    2, 0x0a /* Public */,
      40,    0,  248,    2, 0x0a /* Public */,
      41,    0,  249,    2, 0x0a /* Public */,
      42,    0,  250,    2, 0x0a /* Public */,
      43,    0,  251,    2, 0x0a /* Public */,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void, QMetaType::Bool,   12,
    QMetaType::Void, QMetaType::Double,   14,
    QMetaType::Void, QMetaType::Double,   14,
    QMetaType::Void, QMetaType::Double,   17,
    QMetaType::Void, QMetaType::Double,   19,
    QMetaType::Void, QMetaType::Double,   21,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   27,
    QMetaType::Void, QMetaType::Double,   29,
    QMetaType::Void, QMetaType::Double,   29,
    QMetaType::Void, QMetaType::Double,   32,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   29,
    QMetaType::Void, QMetaType::Double,   29,
    QMetaType::Void, QMetaType::Double,   27,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,

       0        // eod
};

void drone_control_rviz_plugin::DroneControlPanel::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<DroneControlPanel *>(_o);
        Q_UNUSED(_t)
        switch (_id) {
        case 0: _t->onTakeoffClicked(); break;
        case 1: _t->onLandClicked(); break;
        case 2: _t->onHoverModeClicked(); break;
        case 3: _t->onInterceptModeClicked(); break;
        case 4: _t->onPositionModeClicked(); break;
        case 5: _t->onEmergencyStopClicked(); break;
        case 6: _t->onArmClicked(); break;
        case 7: _t->onDisarmClicked(); break;
        case 8: _t->onClearTrajectoryClicked(); break;
        case 9: _t->onShowTrajectoryToggled((*reinterpret_cast< bool(*)>(_a[1]))); break;
        case 10: _t->onTakeoffHeightChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 11: _t->onHoverHeightChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 12: _t->onHoverPositionXChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 13: _t->onHoverPositionYChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 14: _t->onHoverYawChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 15: _t->onKpXyChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 16: _t->onKpZChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 17: _t->onKpYawChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 18: _t->onTargetDistanceChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 19: _t->onMaxVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 20: _t->onPositionVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 21: _t->onPixelDeadZoneChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 22: _t->onKpVxChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 23: _t->onKpVyChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 24: _t->onKpVzChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 25: _t->onKpYawRateChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 26: _t->onVelGainMaxVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 27: _t->onVelGainPositionVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 28: _t->onVelGainTargetDistanceChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 29: _t->updateStatus(); break;
        case 30: _t->updateFSM(); break;
        case 31: _t->publishControlCommand(); break;
        case 32: _t->updateTrajectory(); break;
        default: ;
        }
    }
}

QT_INIT_METAOBJECT const QMetaObject drone_control_rviz_plugin::DroneControlPanel::staticMetaObject = { {
    &rviz::Panel::staticMetaObject,
    qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel.data,
    qt_meta_data_drone_control_rviz_plugin__DroneControlPanel,
    qt_static_metacall,
    nullptr,
    nullptr
} };


const QMetaObject *drone_control_rviz_plugin::DroneControlPanel::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *drone_control_rviz_plugin::DroneControlPanel::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_drone_control_rviz_plugin__DroneControlPanel.stringdata0))
        return static_cast<void*>(this);
    return rviz::Panel::qt_metacast(_clname);
}

int drone_control_rviz_plugin::DroneControlPanel::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = rviz::Panel::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 33)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 33;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 33)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 33;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
