/****************************************************************************
** Meta object code from reading C++ file 'mainwindow.h'
**
** Created by: The Qt Meta Object Compiler version 67 (Qt 5.12.8)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "../../../../src/drone_gui/src/mainwindow.h"
#include <QtCore/qbytearray.h>
#include <QtCore/qmetatype.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'mainwindow.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 67
#error "This file was generated using the moc from 5.12.8. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
struct qt_meta_stringdata_RosWorker_t {
    QByteArrayData data[28];
    char stringdata0[208];
};
#define QT_MOC_LITERAL(idx, ofs, len) \
    Q_STATIC_BYTE_ARRAY_DATA_HEADER_INITIALIZER_WITH_OFFSET(len, \
    qptrdiff(offsetof(qt_meta_stringdata_RosWorker_t, stringdata0) + ofs \
        - idx * sizeof(QByteArrayData)) \
    )
static const qt_meta_stringdata_RosWorker_t qt_meta_stringdata_RosWorker = {
    {
QT_MOC_LITERAL(0, 0, 9), // "RosWorker"
QT_MOC_LITERAL(1, 10, 12), // "poseReceived"
QT_MOC_LITERAL(2, 23, 0), // ""
QT_MOC_LITERAL(3, 24, 1), // "x"
QT_MOC_LITERAL(4, 26, 1), // "y"
QT_MOC_LITERAL(5, 28, 1), // "z"
QT_MOC_LITERAL(6, 30, 4), // "roll"
QT_MOC_LITERAL(7, 35, 5), // "pitch"
QT_MOC_LITERAL(8, 41, 3), // "yaw"
QT_MOC_LITERAL(9, 45, 16), // "velocityReceived"
QT_MOC_LITERAL(10, 62, 2), // "vx"
QT_MOC_LITERAL(11, 65, 2), // "vy"
QT_MOC_LITERAL(12, 68, 2), // "vz"
QT_MOC_LITERAL(13, 71, 15), // "batteryReceived"
QT_MOC_LITERAL(14, 87, 7), // "voltage"
QT_MOC_LITERAL(15, 95, 10), // "percentage"
QT_MOC_LITERAL(16, 106, 13), // "stateReceived"
QT_MOC_LITERAL(17, 120, 9), // "connected"
QT_MOC_LITERAL(18, 130, 5), // "armed"
QT_MOC_LITERAL(19, 136, 4), // "mode"
QT_MOC_LITERAL(20, 141, 6), // "doWork"
QT_MOC_LITERAL(21, 148, 15), // "publishSetpoint"
QT_MOC_LITERAL(22, 164, 9), // "armDisarm"
QT_MOC_LITERAL(23, 174, 3), // "arm"
QT_MOC_LITERAL(24, 178, 7), // "setMode"
QT_MOC_LITERAL(25, 186, 7), // "takeoff"
QT_MOC_LITERAL(26, 194, 8), // "altitude"
QT_MOC_LITERAL(27, 203, 4) // "land"

    },
    "RosWorker\0poseReceived\0\0x\0y\0z\0roll\0"
    "pitch\0yaw\0velocityReceived\0vx\0vy\0vz\0"
    "batteryReceived\0voltage\0percentage\0"
    "stateReceived\0connected\0armed\0mode\0"
    "doWork\0publishSetpoint\0armDisarm\0arm\0"
    "setMode\0takeoff\0altitude\0land"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_RosWorker[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
      10,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       4,       // signalCount

 // signals: name, argc, parameters, tag, flags
       1,    6,   64,    2, 0x06 /* Public */,
       9,    3,   77,    2, 0x06 /* Public */,
      13,    2,   84,    2, 0x06 /* Public */,
      16,    3,   89,    2, 0x06 /* Public */,

 // slots: name, argc, parameters, tag, flags
      20,    0,   96,    2, 0x0a /* Public */,
      21,    4,   97,    2, 0x0a /* Public */,
      22,    1,  106,    2, 0x0a /* Public */,
      24,    1,  109,    2, 0x0a /* Public */,
      25,    1,  112,    2, 0x0a /* Public */,
      27,    0,  115,    2, 0x0a /* Public */,

 // signals: parameters
    QMetaType::Void, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double,    3,    4,    5,    6,    7,    8,
    QMetaType::Void, QMetaType::Double, QMetaType::Double, QMetaType::Double,   10,   11,   12,
    QMetaType::Void, QMetaType::Double, QMetaType::Double,   14,   15,
    QMetaType::Void, QMetaType::Bool, QMetaType::Bool, QMetaType::QString,   17,   18,   19,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double,    3,    4,    5,    8,
    QMetaType::Void, QMetaType::Bool,   23,
    QMetaType::Void, QMetaType::QString,   19,
    QMetaType::Void, QMetaType::Double,   26,
    QMetaType::Void,

       0        // eod
};

void RosWorker::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<RosWorker *>(_o);
        Q_UNUSED(_t)
        switch (_id) {
        case 0: _t->poseReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2])),(*reinterpret_cast< double(*)>(_a[3])),(*reinterpret_cast< double(*)>(_a[4])),(*reinterpret_cast< double(*)>(_a[5])),(*reinterpret_cast< double(*)>(_a[6]))); break;
        case 1: _t->velocityReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2])),(*reinterpret_cast< double(*)>(_a[3]))); break;
        case 2: _t->batteryReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2]))); break;
        case 3: _t->stateReceived((*reinterpret_cast< bool(*)>(_a[1])),(*reinterpret_cast< bool(*)>(_a[2])),(*reinterpret_cast< QString(*)>(_a[3]))); break;
        case 4: _t->doWork(); break;
        case 5: _t->publishSetpoint((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2])),(*reinterpret_cast< double(*)>(_a[3])),(*reinterpret_cast< double(*)>(_a[4]))); break;
        case 6: _t->armDisarm((*reinterpret_cast< bool(*)>(_a[1]))); break;
        case 7: _t->setMode((*reinterpret_cast< const QString(*)>(_a[1]))); break;
        case 8: _t->takeoff((*reinterpret_cast< double(*)>(_a[1]))); break;
        case 9: _t->land(); break;
        default: ;
        }
    } else if (_c == QMetaObject::IndexOfMethod) {
        int *result = reinterpret_cast<int *>(_a[0]);
        {
            using _t = void (RosWorker::*)(double , double , double , double , double , double );
            if (*reinterpret_cast<_t *>(_a[1]) == static_cast<_t>(&RosWorker::poseReceived)) {
                *result = 0;
                return;
            }
        }
        {
            using _t = void (RosWorker::*)(double , double , double );
            if (*reinterpret_cast<_t *>(_a[1]) == static_cast<_t>(&RosWorker::velocityReceived)) {
                *result = 1;
                return;
            }
        }
        {
            using _t = void (RosWorker::*)(double , double );
            if (*reinterpret_cast<_t *>(_a[1]) == static_cast<_t>(&RosWorker::batteryReceived)) {
                *result = 2;
                return;
            }
        }
        {
            using _t = void (RosWorker::*)(bool , bool , QString );
            if (*reinterpret_cast<_t *>(_a[1]) == static_cast<_t>(&RosWorker::stateReceived)) {
                *result = 3;
                return;
            }
        }
    }
}

QT_INIT_METAOBJECT const QMetaObject RosWorker::staticMetaObject = { {
    &QObject::staticMetaObject,
    qt_meta_stringdata_RosWorker.data,
    qt_meta_data_RosWorker,
    qt_static_metacall,
    nullptr,
    nullptr
} };


const QMetaObject *RosWorker::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *RosWorker::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_RosWorker.stringdata0))
        return static_cast<void*>(this);
    return QObject::qt_metacast(_clname);
}

int RosWorker::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = QObject::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 10)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 10;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 10)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 10;
    }
    return _id;
}

// SIGNAL 0
void RosWorker::poseReceived(double _t1, double _t2, double _t3, double _t4, double _t5, double _t6)
{
    void *_a[] = { nullptr, const_cast<void*>(reinterpret_cast<const void*>(&_t1)), const_cast<void*>(reinterpret_cast<const void*>(&_t2)), const_cast<void*>(reinterpret_cast<const void*>(&_t3)), const_cast<void*>(reinterpret_cast<const void*>(&_t4)), const_cast<void*>(reinterpret_cast<const void*>(&_t5)), const_cast<void*>(reinterpret_cast<const void*>(&_t6)) };
    QMetaObject::activate(this, &staticMetaObject, 0, _a);
}

// SIGNAL 1
void RosWorker::velocityReceived(double _t1, double _t2, double _t3)
{
    void *_a[] = { nullptr, const_cast<void*>(reinterpret_cast<const void*>(&_t1)), const_cast<void*>(reinterpret_cast<const void*>(&_t2)), const_cast<void*>(reinterpret_cast<const void*>(&_t3)) };
    QMetaObject::activate(this, &staticMetaObject, 1, _a);
}

// SIGNAL 2
void RosWorker::batteryReceived(double _t1, double _t2)
{
    void *_a[] = { nullptr, const_cast<void*>(reinterpret_cast<const void*>(&_t1)), const_cast<void*>(reinterpret_cast<const void*>(&_t2)) };
    QMetaObject::activate(this, &staticMetaObject, 2, _a);
}

// SIGNAL 3
void RosWorker::stateReceived(bool _t1, bool _t2, QString _t3)
{
    void *_a[] = { nullptr, const_cast<void*>(reinterpret_cast<const void*>(&_t1)), const_cast<void*>(reinterpret_cast<const void*>(&_t2)), const_cast<void*>(reinterpret_cast<const void*>(&_t3)) };
    QMetaObject::activate(this, &staticMetaObject, 3, _a);
}
struct qt_meta_stringdata_MainWindow_t {
    QByteArrayData data[35];
    char stringdata0[406];
};
#define QT_MOC_LITERAL(idx, ofs, len) \
    Q_STATIC_BYTE_ARRAY_DATA_HEADER_INITIALIZER_WITH_OFFSET(len, \
    qptrdiff(offsetof(qt_meta_stringdata_MainWindow_t, stringdata0) + ofs \
        - idx * sizeof(QByteArrayData)) \
    )
static const qt_meta_stringdata_MainWindow_t qt_meta_stringdata_MainWindow = {
    {
QT_MOC_LITERAL(0, 0, 10), // "MainWindow"
QT_MOC_LITERAL(1, 11, 14), // "onPoseReceived"
QT_MOC_LITERAL(2, 26, 0), // ""
QT_MOC_LITERAL(3, 27, 1), // "x"
QT_MOC_LITERAL(4, 29, 1), // "y"
QT_MOC_LITERAL(5, 31, 1), // "z"
QT_MOC_LITERAL(6, 33, 4), // "roll"
QT_MOC_LITERAL(7, 38, 5), // "pitch"
QT_MOC_LITERAL(8, 44, 3), // "yaw"
QT_MOC_LITERAL(9, 48, 18), // "onVelocityReceived"
QT_MOC_LITERAL(10, 67, 2), // "vx"
QT_MOC_LITERAL(11, 70, 2), // "vy"
QT_MOC_LITERAL(12, 73, 2), // "vz"
QT_MOC_LITERAL(13, 76, 17), // "onBatteryReceived"
QT_MOC_LITERAL(14, 94, 7), // "voltage"
QT_MOC_LITERAL(15, 102, 10), // "percentage"
QT_MOC_LITERAL(16, 113, 15), // "onStateReceived"
QT_MOC_LITERAL(17, 129, 9), // "connected"
QT_MOC_LITERAL(18, 139, 5), // "armed"
QT_MOC_LITERAL(19, 145, 4), // "mode"
QT_MOC_LITERAL(20, 150, 16), // "onConnectClicked"
QT_MOC_LITERAL(21, 167, 12), // "onArmClicked"
QT_MOC_LITERAL(22, 180, 16), // "onTakeoffClicked"
QT_MOC_LITERAL(23, 197, 13), // "onLandClicked"
QT_MOC_LITERAL(24, 211, 16), // "onSetModeClicked"
QT_MOC_LITERAL(25, 228, 13), // "onGoToClicked"
QT_MOC_LITERAL(26, 242, 20), // "onAddWaypointClicked"
QT_MOC_LITERAL(27, 263, 23), // "onRemoveWaypointClicked"
QT_MOC_LITERAL(28, 287, 21), // "onStartMissionClicked"
QT_MOC_LITERAL(29, 309, 20), // "onStopMissionClicked"
QT_MOC_LITERAL(30, 330, 23), // "onClearWaypointsClicked"
QT_MOC_LITERAL(31, 354, 13), // "updateMission"
QT_MOC_LITERAL(32, 368, 26), // "onWaypointTableItemChanged"
QT_MOC_LITERAL(33, 395, 3), // "row"
QT_MOC_LITERAL(34, 399, 6) // "column"

    },
    "MainWindow\0onPoseReceived\0\0x\0y\0z\0roll\0"
    "pitch\0yaw\0onVelocityReceived\0vx\0vy\0"
    "vz\0onBatteryReceived\0voltage\0percentage\0"
    "onStateReceived\0connected\0armed\0mode\0"
    "onConnectClicked\0onArmClicked\0"
    "onTakeoffClicked\0onLandClicked\0"
    "onSetModeClicked\0onGoToClicked\0"
    "onAddWaypointClicked\0onRemoveWaypointClicked\0"
    "onStartMissionClicked\0onStopMissionClicked\0"
    "onClearWaypointsClicked\0updateMission\0"
    "onWaypointTableItemChanged\0row\0column"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_MainWindow[] = {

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
       1,    6,   99,    2, 0x08 /* Private */,
       9,    3,  112,    2, 0x08 /* Private */,
      13,    2,  119,    2, 0x08 /* Private */,
      16,    3,  124,    2, 0x08 /* Private */,
      20,    0,  131,    2, 0x08 /* Private */,
      21,    0,  132,    2, 0x08 /* Private */,
      22,    0,  133,    2, 0x08 /* Private */,
      23,    0,  134,    2, 0x08 /* Private */,
      24,    0,  135,    2, 0x08 /* Private */,
      25,    0,  136,    2, 0x08 /* Private */,
      26,    0,  137,    2, 0x08 /* Private */,
      27,    0,  138,    2, 0x08 /* Private */,
      28,    0,  139,    2, 0x08 /* Private */,
      29,    0,  140,    2, 0x08 /* Private */,
      30,    0,  141,    2, 0x08 /* Private */,
      31,    0,  142,    2, 0x08 /* Private */,
      32,    2,  143,    2, 0x08 /* Private */,

 // slots: parameters
    QMetaType::Void, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double, QMetaType::Double,    3,    4,    5,    6,    7,    8,
    QMetaType::Void, QMetaType::Double, QMetaType::Double, QMetaType::Double,   10,   11,   12,
    QMetaType::Void, QMetaType::Double, QMetaType::Double,   14,   15,
    QMetaType::Void, QMetaType::Bool, QMetaType::Bool, QMetaType::QString,   17,   18,   19,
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
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void, QMetaType::Int, QMetaType::Int,   33,   34,

       0        // eod
};

void MainWindow::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<MainWindow *>(_o);
        Q_UNUSED(_t)
        switch (_id) {
        case 0: _t->onPoseReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2])),(*reinterpret_cast< double(*)>(_a[3])),(*reinterpret_cast< double(*)>(_a[4])),(*reinterpret_cast< double(*)>(_a[5])),(*reinterpret_cast< double(*)>(_a[6]))); break;
        case 1: _t->onVelocityReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2])),(*reinterpret_cast< double(*)>(_a[3]))); break;
        case 2: _t->onBatteryReceived((*reinterpret_cast< double(*)>(_a[1])),(*reinterpret_cast< double(*)>(_a[2]))); break;
        case 3: _t->onStateReceived((*reinterpret_cast< bool(*)>(_a[1])),(*reinterpret_cast< bool(*)>(_a[2])),(*reinterpret_cast< QString(*)>(_a[3]))); break;
        case 4: _t->onConnectClicked(); break;
        case 5: _t->onArmClicked(); break;
        case 6: _t->onTakeoffClicked(); break;
        case 7: _t->onLandClicked(); break;
        case 8: _t->onSetModeClicked(); break;
        case 9: _t->onGoToClicked(); break;
        case 10: _t->onAddWaypointClicked(); break;
        case 11: _t->onRemoveWaypointClicked(); break;
        case 12: _t->onStartMissionClicked(); break;
        case 13: _t->onStopMissionClicked(); break;
        case 14: _t->onClearWaypointsClicked(); break;
        case 15: _t->updateMission(); break;
        case 16: _t->onWaypointTableItemChanged((*reinterpret_cast< int(*)>(_a[1])),(*reinterpret_cast< int(*)>(_a[2]))); break;
        default: ;
        }
    }
}

QT_INIT_METAOBJECT const QMetaObject MainWindow::staticMetaObject = { {
    &QMainWindow::staticMetaObject,
    qt_meta_stringdata_MainWindow.data,
    qt_meta_data_MainWindow,
    qt_static_metacall,
    nullptr,
    nullptr
} };


const QMetaObject *MainWindow::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *MainWindow::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_MainWindow.stringdata0))
        return static_cast<void*>(this);
    return QMainWindow::qt_metacast(_clname);
}

int MainWindow::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = QMainWindow::qt_metacall(_c, _id, _a);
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
