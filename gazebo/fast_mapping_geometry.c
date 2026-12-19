/* Equivalent grid crossing and slab clipping for the owned simulator mapper. */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <math.h>
#include <stdlib.h>

#define CELL 0.5
#define EPSILON 1e-12
#define COORDINATE_LIMIT 64.0
#define MAX_CROSSINGS 770

static int compare_double(const void *left, const void *right)
{
    double a = *(const double *)left, b = *(const double *)right;
    return (a > b) - (a < b);
}

static PyObject *grid_cells(PyObject *self, PyObject *args)
{
    double start[3], end[3], delta[3];
    if (!PyArg_ParseTuple(args, "(ddd)(ddd)", &start[0], &start[1], &start[2],
                          &end[0], &end[1], &end[2])) {
        return NULL;
    }
    double crossings[MAX_CROSSINGS] = {0.0, 1.0};
    size_t count = 2;
    int stationary = 1;
    for (int axis = 0; axis < 3; ++axis) {
        double first = start[axis], last = end[axis];
        if (!isfinite(first) || !isfinite(last) ||
            fabs(first) > COORDINATE_LIMIT || fabs(last) > COORDINATE_LIMIT) {
            Py_RETURN_NOTIMPLEMENTED;
        }
        delta[axis] = last - first;
        if (first == last) {
            continue;
        }
        stationary = 0;
        int low = (int)floor(fmin(first, last) / CELL) + 1;
        int high = (int)ceil(fmax(first, last) / CELL);
        for (int boundary = low; boundary < high; ++boundary) {
            crossings[count++] = (boundary * CELL - first) / delta[axis];
        }
    }
    PyObject *cells = PySet_New(NULL);
    if (!cells || stationary) {
        return cells;
    }
    qsort(crossings, count, sizeof(double), compare_double);
    for (size_t n = 1; n < count; ++n) {
        if (crossings[n] - crossings[n - 1] <= EPSILON) {
            continue;
        }
        double middle = (crossings[n - 1] + crossings[n]) / 2;
        int voxel[3];
        for (int axis = 0; axis < 3; ++axis) {
            voxel[axis] = (int)floor((start[axis] + middle * delta[axis]) / CELL);
        }
        PyObject *cell = Py_BuildValue("(iii)", voxel[0], voxel[1], voxel[2]);
        if (!cell || PySet_Add(cells, cell) < 0) {
            Py_XDECREF(cell);
            Py_DECREF(cells);
            return NULL;
        }
        Py_DECREF(cell);
    }
    return cells;
}

static PyObject *crosses_interior(PyObject *self, PyObject *args)
{
    double start[3], delta[3], index[3], margin;
    if (!PyArg_ParseTuple(args, "(ddd)(ddd)(ddd)d", &start[0], &start[1], &start[2],
                          &delta[0], &delta[1], &delta[2], &index[0], &index[1], &index[2], &margin)) {
        return NULL;
    }
    double entry = 0.0, exit = 1.0;
    for (int axis = 0; axis < 3; ++axis) {
        double low = index[axis] * CELL + margin;
        double high = (index[axis] + 1) * CELL - margin;
        double origin = start[axis], step = delta[axis];
        if (step == 0.0) {
            if (!(low < origin && origin < high)) {
                Py_RETURN_FALSE;
            }
            continue;
        }
        double first = (low - origin) / step;
        double last = (high - origin) / step;
        entry = fmax(entry, fmin(first, last));
        exit = fmin(exit, fmax(first, last));
        if (exit - entry <= EPSILON) {
            Py_RETURN_FALSE;
        }
    }
    Py_RETURN_TRUE;
}

static PyMethodDef methods[] = {
    {"grid_cells", grid_cells, METH_VARARGS, NULL},
    {"crosses_interior", crosses_interior, METH_VARARGS, NULL},
    {NULL, NULL, 0, NULL}
};

static struct PyModuleDef module = {
    .m_base = PyModuleDef_HEAD_INIT,
    .m_name = "_fast_mapping_geometry",
    .m_size = -1,
    .m_methods = methods
};

PyMODINIT_FUNC PyInit__fast_mapping_geometry(void)
{
    return PyModule_Create(&module);
}
