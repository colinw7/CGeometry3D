#include <CPSysEulerIntegrator.h>
#include <CPSysSystem.h>

CPSysEulerIntegrator::
CPSysEulerIntegrator(CPSysSystem *s) :
 s_(s)
{
}

void
CPSysEulerIntegrator::
step(double t)
{
  s_->clearForces();
  s_->applyForces();

  uint numParticles = s_->numberOfParticles();

  for (uint i = 0; i < numParticles; i++) {
    auto *p = s_->getParticle(i);

    if (p->isFree()) {
      //p->velocity()->add(p->force()->divideBy(p->mass()*t));
      p->velocity()->add(p->force()->multiplyBy(t/p->mass()));

      //p->position()->add(p->velocity()->divideBy(t));
      p->position()->add(p->velocity()->multiplyBy(t));
    }
  }
}
