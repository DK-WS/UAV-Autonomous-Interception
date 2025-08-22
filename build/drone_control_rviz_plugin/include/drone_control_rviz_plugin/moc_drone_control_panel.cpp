/****************************************************************************
** Meta object code from reading C++ file 'drone_control_panel.h'
**
** Created by: The Qt Meta Object Compiler version 67 (Qt 5.12.8)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "../../../../src/drone_control_rviz_plugin/include/drone_control_rviz_plugin/drone_control_panel.h"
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
    QByteArrayData data[23];
    char stringdata0[441];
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
QT_MOC_LITERAL(4, 77, 23), // "onStartInterceptClicked"
QT_MOC_LITERAL(5, 101, 22), // "onStopInterceptClicked"
QT_MOC_LITERAL(6, 124, 22), // "onEmergencyStopClicked"
QT_MOC_LITERAL(7, 147, 12), // "onArmClicked"
QT_MOC_LITERAL(8, 160, 15), // "onDisarmClicked"
QT_MOC_LITERAL(9, 176, 18), // "onHoverModeClicked"
QT_MOC_LITERAL(10, 195, 28), // "onStartVisualTrackingClicked"
QT_MOC_LITERAL(11, 224, 27), // "onStopVisualTrackingClicked"
QT_MOC_LITERAL(12, 252, 22), // "onTakeoffHeightChanged"
QT_MOC_LITERAL(13, 275, 6), // "height"
QT_MOC_LITERAL(14, 282, 26), // "onInterceptDistanceChanged"
QT_MOC_LITERAL(15, 309, 8), // "distance"
QT_MOC_LITERAL(16, 318, 23), // "onInterceptSpeedChanged"
QT_MOC_LITERAL(17, 342, 5), // "speed"
QT_MOC_LITERAL(18, 348, 30), // "onVisualTrackingEnabledChanged"
QT_MOC_LITERAL(19, 379, 7), // "enabled"
QT_MOC_LITERAL(20, 387, 12), // "updateStatus"
QT_MOC_LITERAL(21, 400, 18), // "updateInterceptFSM"
QT_MOC_LITERAL(22, 419, 21) // "publishControlCommand"

    },
    "drone_control_rviz_plugin::DroneControlPanel\0"
    "onTakeoffClicked\0\0onLandClicked\0"
    "onStartInterceptClicked\0onStopInterceptClicked\0"
    "onEmergencyStopClicked\0onArmClicked\0"
    "onDisarmClicked\0onHoverModeClicked\0"
    "onStartVisualTrackingClicked\0"
    "onStopVisualTrackingClicked\0"
    "onTakeoffHeightChanged\0height\0"
    "onInterceptDistanceChanged\0distance\0"
    "onInterceptSpeedChanged\0speed\0"
    "onVisualTrackingEnabledChanged\0enabled\0"
    "updateStatus\0updateInterceptFSM\0"
    "publishControlCommand"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_drone_control_rviz_plugin__DroneControlPanel[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
      17,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags
       1,    0,   99,    2, 0x0a /* Public */,
       3,    0,  100,    2, 0x0a /* Public */,
       4,    0,  101,    2, 0x0a /* Public */,
       5,    0,  102,    2, 0x0a /* Public */,
       6,    0,  103,    2, 0x0a /* Public */,
       7,    0,  104,    2, 0x0a /* Public */,
       8,    0,  105,    2, 0x0a /* Public */,
       9,    0,  106,    2, 0x0a /* Public */,
      10,    0,  107,    2, 0x0a /* Public */,
      11,    0,  108,    2, 0x0a /* Public */,
      12,    1,  109,    2, 0x0a /* Public */,
      14,    1,  112,    2, 0x0a /* Public */,
      16,    1,  115,    2, 0x0a /* Public */,
      18,    1,  118,    2, 0x0a /* Public */,
      20,    0,  121,    2, 0x0a /* Public */,
      21,    0,  122,    2, 0x0a /* Public */,
      22,    0,  123,    2, 0x0a /* Public */,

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
    QMetaType::Void,
    QMetaType::Void, QMetaType::Double,   13,
    QMetaType::Void, QMetaType::Double,   15,
    QMetaType::Void, QMetaType::Double,   17,
    QMetaType::Void, QMetaType::Bool,   19,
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
        case 2: _t->onStartInterceptClicked(); break;
        case 3: _t->onStopInterceptClicked(); break;
        case 4: _t->onEmergencyStopClicked(); break;
        case 5: _t->onArmClicked(); break;
        case 6: _t->onDisarmClicked(); break;
        case 7: _t->onHoverModeClicked(); break;
        case 8: _t->onStartVisualTrackingClicked(); break;
        case 9: _t->onStopVisualTrackingClicked(); break;
        case 10: _t->onTakeoffHeightChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 11: _t->onInterceptDistanceChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 12: _t->onInterceptSpeedChanged((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 13: _t->onVisualTrackingEnabledChanged((*reinterpret_cast< bool(*)>(_a[1]))); break;
        case 14: _t->updateStatus(); break;
        case 15: _t->updateInterceptFSM(); break;
        case 16: _t->publishControlCommand(); break;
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
        if (_id < 17)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 17;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 17)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 17;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
