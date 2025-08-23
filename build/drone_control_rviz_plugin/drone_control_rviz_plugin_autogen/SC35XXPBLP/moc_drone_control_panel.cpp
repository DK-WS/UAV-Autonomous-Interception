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
    QByteArrayData data[32];
    char stringdata0[504];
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
QT_MOC_LITERAL(10, 193, 22), // "onTakeoffHeightChanged"
QT_MOC_LITERAL(11, 216, 6), // "height"
QT_MOC_LITERAL(12, 223, 23), // "onHoverPositionXChanged"
QT_MOC_LITERAL(13, 247, 1), // "x"
QT_MOC_LITERAL(14, 249, 23), // "onHoverPositionYChanged"
QT_MOC_LITERAL(15, 273, 1), // "y"
QT_MOC_LITERAL(16, 275, 17), // "onHoverYawChanged"
QT_MOC_LITERAL(17, 293, 3), // "yaw"
QT_MOC_LITERAL(18, 297, 13), // "onKpXyChanged"
QT_MOC_LITERAL(19, 311, 2), // "kp"
QT_MOC_LITERAL(20, 314, 12), // "onKpZChanged"
QT_MOC_LITERAL(21, 327, 14), // "onKpYawChanged"
QT_MOC_LITERAL(22, 342, 23), // "onTargetDistanceChanged"
QT_MOC_LITERAL(23, 366, 8), // "distance"
QT_MOC_LITERAL(24, 375, 20), // "onMaxVelocityChanged"
QT_MOC_LITERAL(25, 396, 8), // "velocity"
QT_MOC_LITERAL(26, 405, 25), // "onPositionVelocityChanged"
QT_MOC_LITERAL(27, 431, 22), // "onPixelDeadZoneChanged"
QT_MOC_LITERAL(28, 454, 4), // "zone"
QT_MOC_LITERAL(29, 459, 12), // "updateStatus"
QT_MOC_LITERAL(30, 472, 9), // "updateFSM"
QT_MOC_LITERAL(31, 482, 21) // "publishControlCommand"

    },
    "drone_control_rviz_plugin::DroneControlPanel\0"
    "onTakeoffClicked\0\0onLandClicked\0"
    "onHoverModeClicked\0onInterceptModeClicked\0"
    "onPositionModeClicked\0onEmergencyStopClicked\0"
    "onArmClicked\0onDisarmClicked\0"
    "onTakeoffHeightChanged\0height\0"
    "onHoverPositionXChanged\0x\0"
    "onHoverPositionYChanged\0y\0onHoverYawChanged\0"
    "yaw\0onKpXyChanged\0kp\0onKpZChanged\0"
    "onKpYawChanged\0onTargetDistanceChanged\0"
    "distance\0onMaxVelocityChanged\0velocity\0"
    "onPositionVelocityChanged\0"
    "onPixelDeadZoneChanged\0zone\0updateStatus\0"
    "updateFSM\0publishControlCommand"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_drone_control_rviz_plugin__DroneControlPanel[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
      22,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags
       1,    0,  124,    2, 0x0a /* Public */,
       3,    0,  125,    2, 0x0a /* Public */,
       4,    0,  126,    2, 0x0a /* Public */,
       5,    0,  127,    2, 0x0a /* Public */,
       6,    0,  128,    2, 0x0a /* Public */,
       7,    0,  129,    2, 0x0a /* Public */,
       8,    0,  130,    2, 0x0a /* Public */,
       9,    0,  131,    2, 0x0a /* Public */,
      10,    1,  132,    2, 0x0a /* Public */,
      12,    1,  135,    2, 0x0a /* Public */,
      14,    1,  138,    2, 0x0a /* Public */,
      16,    1,  141,    2, 0x0a /* Public */,
      18,    1,  144,    2, 0x0a /* Public */,
      20,    1,  147,    2, 0x0a /* Public */,
      21,    1,  150,    2, 0x0a /* Public */,
      22,    1,  153,    2, 0x0a /* Public */,
      24,    1,  156,    2, 0x0a /* Public */,
      26,    1,  159,    2, 0x0a /* Public */,
      27,    1,  162,    2, 0x0a /* Public */,
      29,    0,  165,    2, 0x0a /* Public */,
      30,    0,  166,    2, 0x0a /* Public */,
      31,    0,  167,    2, 0x0a /* Public */,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void, QMetaType::Double,   11,
    QMetaType::Void, QMetaType::Double,   13,
    QMetaType::Void, QMetaType::Double,   15,
    QMetaType::Void, QMetaType::Double,   17,
    QMetaType::Void, QMetaType::Double,   19,
    QMetaType::Void, QMetaType::Double,   19,
    QMetaType::Void, QMetaType::Double,   19,
    QMetaType::Void, QMetaType::Double,   23,
    QMetaType::Void, QMetaType::Double,   25,
    QMetaType::Void, QMetaType::Double,   25,
    QMetaType::Void, QMetaType::Double,   28,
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
        case 8: _t->onTakeoffHeightChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 9: _t->onHoverPositionXChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 10: _t->onHoverPositionYChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 11: _t->onHoverYawChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 12: _t->onKpXyChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 13: _t->onKpZChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 14: _t->onKpYawChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 15: _t->onTargetDistanceChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 16: _t->onMaxVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 17: _t->onPositionVelocityChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 18: _t->onPixelDeadZoneChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 19: _t->updateStatus(); break;
        case 20: _t->updateFSM(); break;
        case 21: _t->publishControlCommand(); break;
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
        if (_id < 22)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 22;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 22)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 22;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
