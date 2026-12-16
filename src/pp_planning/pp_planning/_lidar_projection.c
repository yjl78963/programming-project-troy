#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <math.h>
#include <string.h>
#ifndef TROY_LIDAR_SOURCE_SHA256
#define TROY_LIDAR_SOURCE_SHA256 "unverified"
#endif

static double read1(const Py_buffer *v, Py_ssize_t i) {
    double result;
    memcpy(&result, (char *)v->buf+i*v->strides[0], sizeof(result));
    return result;
}
static double read2(const Py_buffer *v, Py_ssize_t i, Py_ssize_t j) {
    double result;
    memcpy(&result, (char *)v->buf+i*v->strides[0]+j*v->strides[1], sizeof(result));
    return result;
}
static void write1(Py_buffer *v, Py_ssize_t i, double value) {
    memcpy((char *)v->buf+i*v->strides[0], &value, sizeof(value));
}
static PyObject *project(PyObject *self, PyObject *args) {
    PyObject *objects[6];
    Py_buffer b[6] = {{0}};
    double *best = NULL;
    if (!PyArg_ParseTuple(args, "OOOOOO", &objects[0], &objects[1],
                         &objects[2], &objects[3], &objects[4], &objects[5])) return NULL;
    for (int i=0; i<6; ++i) {
        int flags=PyBUF_STRIDES|PyBUF_FORMAT;
        if (i>=4) flags|=PyBUF_WRITABLE;
        if (PyObject_GetBuffer(objects[i], &b[i], flags)<0) goto error;
        if (b[i].itemsize!=sizeof(double) || !b[i].format || strcmp(b[i].format,"d") ||
            b[i].ndim!=(i<3?2:1)) {
            PyErr_SetString(PyExc_ValueError,"Expected float64 matrix/vector buffers");
            goto error;
        }
    }
    Py_ssize_t segments=b[3].shape[0], n=b[1].shape[0];
    if (segments<1 || b[0].shape[0]!=segments+1 || b[0].shape[1]!=2 ||
        b[1].shape[1]!=3 || b[2].shape[0]!=segments || b[2].shape[1]!=2 ||
        b[4].shape[0]!=n || b[5].shape[0]!=n || n>PY_SSIZE_T_MAX/(Py_ssize_t)sizeof(double)) {
        PyErr_SetString(PyExc_ValueError,"Inconsistent projection shapes"); goto error;
    }
    if (n) {
        best=PyMem_Malloc((size_t)n*sizeof(double));
        if (!best) {PyErr_NoMemory(); goto error;}
    }
    /* Keep the exact NumPy binary64 operation order; build disables FMA
       contraction/fast-math. No Python/GIL work occurs inside the loop. */
    Py_BEGIN_ALLOW_THREADS
    for (Py_ssize_t i=0;i<n;++i) {
        best[i]=INFINITY; write1(&b[4],i,0.);write1(&b[5],i,0.);
    }
    double offset=0.;
    for (Py_ssize_t s=0;s<segments;++s) {
        double x=read2(&b[0],s,0), y=read2(&b[0],s,1);
        double tx=read2(&b[2],s,0), ty=read2(&b[2],s,1), length=read1(&b[3],s);
        for (Py_ssize_t i=0;i<n;++i) {
            double dx=read2(&b[1],i,0)-x, dy=read2(&b[1],i,1)-y;
            double raw=dx*tx+dy*ty;
            double clipped=raw<=0.?0.:(raw>=length?length:raw);
            double ex=dx-clipped*tx, ey=dy-clipped*ty;
            double distance=ex*ex+ey*ey;
            if (distance<best[i]) {
                if ((s==0 && raw<0.) || (s==segments-1 && raw>length)) clipped=raw;
                best[i]=distance;
                write1(&b[4],i,offset+clipped);
                write1(&b[5],i,-dx*ty+dy*tx);
            }
        }
        offset+=length;
    }
    Py_END_ALLOW_THREADS
    PyMem_Free(best);
    for (int i=0;i<6;++i) PyBuffer_Release(&b[i]);
    Py_RETURN_NONE;
error:
    PyMem_Free(best);
    for (int i=0;i<6;++i) if (b[i].obj) PyBuffer_Release(&b[i]);
    return NULL;
}

typedef struct {double x,y,z,norm,root;} VisibilityRay;
static PyObject *visible_window(PyObject *self,PyObject *args) {
    PyObject *objects[3];Py_buffer b[3]={{0}};VisibilityRay *rays=NULL;
    if (!PyArg_ParseTuple(args,"OOO",&objects[0],&objects[1],&objects[2])) return NULL;
    for(int i=0;i<3;++i) {
        if(PyObject_GetBuffer(objects[i],&b[i],PyBUF_STRIDES|PyBUF_FORMAT)<0) goto bad;
        if(b[i].itemsize!=sizeof(double)||!b[i].format||strcmp(b[i].format,"d")||b[i].ndim!=(i==1?1:2)) {
            PyErr_SetString(PyExc_ValueError,"Invalid ray buffers");goto bad;
        }
    }
    Py_ssize_t n=b[0].shape[0],m=b[2].shape[0];
    if(n<1||n>100000||m<1||m>2048||b[0].shape[1]!=3||b[1].shape[0]!=3||b[2].shape[1]!=3) {
        PyErr_SetString(PyExc_ValueError,"Invalid ray dimensions");goto bad;
    }
    Py_ssize_t limit=2000000/m;
    if(limit>4096)limit=4096;
    rays=PyMem_Malloc((size_t)limit*sizeof(VisibilityRay));
    if(!rays){PyErr_NoMemory();goto bad;}
    double low[3]={INFINITY,INFINITY,INFINITY},high[3]={-INFINITY,-INFINITY,-INFINITY},emitter[3];
    for(int k=0;k<3;++k)emitter[k]=read1(&b[1],k);
    Py_ssize_t count=0,covered=0;int occupied=0,budget=0;
    Py_BEGIN_ALLOW_THREADS
    for(Py_ssize_t j=0;j<m;++j)for(int k=0;k<3;++k) {
        double v=read2(&b[2],j,k);if(v<low[k])low[k]=v;if(v>high[k])high[k]=v;
    }
    for(Py_ssize_t i=0;i<n;++i) {
        double p[3],d[3];int inside=1,valid=1;double enter=0.,exit=1.,norm=0.;
        for(int k=0;k<3;++k) {
            p[k]=read2(&b[0],i,k);d[k]=p[k]-emitter[k];norm+=d[k]*d[k];
            if(!isfinite(p[k]))valid=0;
            if(p[k]<low[k]-.3||p[k]>high[k]+.3)inside=0;
            if(d[k]==0.) {if(emitter[k]<low[k]-.1||emitter[k]>high[k]+.1)valid=0;}
            else {
                double a=(low[k]-.1-emitter[k])/d[k],z=(high[k]+.1-emitter[k])/d[k];
                if(a>z){double tmp=a;a=z;z=tmp;}
                if(a>enter)enter=a;
                if(z<exit)exit=z;
            }
        }
        if(inside&&p[2]>.1){occupied=1;break;}
        if(valid&&norm>1.&&enter<=exit) {
            if(count>=limit){budget=1;break;}
            rays[count++]=(VisibilityRay){d[0],d[1],d[2],norm,sqrt(norm)};
        }
    }
    if(!occupied&&!budget)for(Py_ssize_t j=0;j<m;++j) {
        double x=read2(&b[2],j,0)-emitter[0],y=read2(&b[2],j,1)-emitter[1],z=read2(&b[2],j,2)-emitter[2];
        int supported=0;
        for(Py_ssize_t i=0;i<count;++i) {
            VisibilityRay r=rays[i];double f=(x*r.x+y*r.y+z*r.z)/r.norm;
            if(f<=0.||f>=1.||(1.-f)*r.root<.5)continue;
            double dx=x-f*r.x,dy=y-f*r.y,dz=z-f*r.z;
            if(dx*dx+dy*dy+dz*dz<=.0025+1e-12){supported=1;break;}
        }
        if(!supported)break;
        ++covered;
    }
    Py_END_ALLOW_THREADS
    PyMem_Free(rays);for(int i=0;i<3;++i)PyBuffer_Release(&b[i]);
    return Py_BuildValue("(nnii)",covered,count,occupied,budget);
bad:
    PyMem_Free(rays);for(int i=0;i<3;++i)if(b[i].obj)PyBuffer_Release(&b[i]);return NULL;
}

static PyMethodDef methods[]={{"visible_window",visible_window,METH_VARARGS,"Bounded positive ray coverage."},{"project",project,METH_VARARGS,"Exact binary64 route projection."},{NULL,NULL,0,NULL}};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_lidar_projection",NULL,-1,methods};
PyMODINIT_FUNC PyInit__lidar_projection(void) {
    PyObject *result=PyModule_Create(&module);
    if (result && PyModule_AddStringConstant(result,"SOURCE_SHA256",TROY_LIDAR_SOURCE_SHA256)<0) {
        Py_DECREF(result);return NULL;
    }
    return result;
}
