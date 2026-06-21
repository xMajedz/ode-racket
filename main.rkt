#lang racket/base
(require ffi/unsafe ffi/unsafe/define)

(define lib-ode (ffi-lib "libode"))
(define-ffi-definer define-ode lib-ode)

(define dReal _double)
(define dReal-pointer (_cpointer 'dReal))

(define dWorldID (_cpointer 'dWorldID))
(define dSpaceID (_cpointer 'dSpaceID))

(define dGeomID (_cpointer 'dGeomID))
(define dBodyID (_cpointer 'dBodyID))

(define dJointGroupID (_cpointer/null 'dJointGroupID))

(define dVector3 (_array dReal 4))
(define dMatrix3 (_array dReal (* 3 4)))

;(define nearCallback (_fun (_cpointer/null '_void) dGeomID dGeomID -> _void))
(define nearCallback (_fun _pointer dGeomID dGeomID -> _void))

(define-cstruct _dMass ([mass dReal] [c dVector3] [I dMatrix3]))

(define-ode dInitODE (_fun -> _void))

(define-ode dWorldCreate (_fun -> dWorldID))
(define-ode dWorldSetGravity (_fun dWorldID dReal dReal dReal -> _void))

(define-ode dHashSpaceCreate (_fun dJointGroupID -> dSpaceID))

(define-ode dJointGroupCreate (_fun dJointGroupID -> dJointGroupID))

(define-ode dCreatePlane (_fun dSpaceID dReal dReal dReal dReal -> dGeomID))
(define-ode dCreateSphere (_fun dSpaceID dReal -> dGeomID))

(define-ode dMassSetSphere (_fun _dMass-pointer dReal dReal -> _void))

(define-ode dBodyCreate (_fun dWorldID -> dBodyID))

(define-ode dBodySetMass (_fun dBodyID _dMass-pointer -> _void))

(define-ode dBodySetPosition (_fun dBodyID dReal dReal dReal -> _void))
(define-ode dBodyGetPosition (_fun dBodyID -> dReal-pointer))

(define-ode dGeomSetBody (_fun dGeomID dBodyID -> _void))

;(define-ode dSpaceCollide (_fun dSpaceID (_cpointer/null '_void) nearCallback -> _void))
(define-ode dSpaceCollide (_fun dSpaceID _pointer nearCallback -> _void))

(define-ode dWorldStep (_fun dWorldID dReal -> _void))
(define-ode dJointGroupEmpty (_fun dJointGroupID -> _void))

(define-ode dJointGroupDestroy (_fun dJointGroupID -> _void))
(define-ode dSpaceDestroy (_fun dSpaceID -> _void))
(define-ode dWorldDestroy (_fun dWorldID -> _void))

(define-ode dCloseODE (_fun -> _void))

(dInitODE)

(define world (dWorldCreate))
(dWorldSetGravity world 0.0 0.0 (- 10.0))

(define space (dHashSpaceCreate #f))
(define contactgroup (dJointGroupCreate #f))
(define floor (dCreatePlane space 0.0 0.0 1.0 0.0))

(define mass (make-dMass
              0.0
              (ptr-ref (malloc dVector3) dVector3 0)
              (ptr-ref (malloc dMatrix3) dMatrix3 0)))
(dMassSetSphere mass 1.0 0.2)

(define sphere-body (dBodyCreate world))
(dBodySetMass sphere-body mass)
(dBodySetPosition sphere-body 0.0 0.0 10.0)

(define sphere-geom (dCreateSphere space 1.0))
(dGeomSetBody sphere-geom sphere-body)

(define near-callback (lambda (data o1 o2) (ptr-set! data _int 0)))

(define step 0.001)
(define user-data (_cpointer '_int))
(define sim (ptr-ref (malloc user-data) user-data 0))
(ptr-set! sim _int 1)

(define step-simulation (lambda () (begin
                  (displayln (array-ref (ptr-ref (dBodyGetPosition sphere-body) dVector3 0) 2))
                  (dSpaceCollide space sim near-callback)
                  (dWorldStep world step)
                  (dJointGroupEmpty contactgroup))))

(for ([i (in-naturals)] #:break (= (ptr-ref sim _int) 0)) (step-simulation))

(dJointGroupDestroy contactgroup)
(dSpaceDestroy space)
(dWorldDestroy world)

(dCloseODE)
