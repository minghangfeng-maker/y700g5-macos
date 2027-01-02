/* SPDX-License-Identifier: MIT */
#include "GpuDevice.h"

static bool passed(uint32_t fence,uint32_t seq) {return int32_t(fence-seq)>=0;}
static uint64_t used(const GpuJob *job) {return __atomic_load_n(&job->owner->used,__ATOMIC_RELAXED);}

bool GpuScheduler::init(GpuRings *rings)
{
    rings_=rings;
    return completion_.init();
}

unsigned GpuScheduler::ringFor(GpuJob *job) const
{
    if(__atomic_load_n(&job->marking,__ATOMIC_ACQUIRE) || (job->cold && !job->skipped))return NotYet;
    unsigned ring=(rings_->singleRing() || job->desktop)?unsigned(GpuRings::Desktop):1;
    while(!rings_->singleRing() && !job->desktop && ring<FreeRing && !(lanes_[ring].depth() && lanes_[ring].owner==job->owner))++ring;
    if(ring!=FreeRing && lanes_[ring].depth()>=RingDepth)return NotYet;
    /* A ring runs its jobs in order, so what waits for one may follow it there. The other rings' have to be done. */
    const auto met=[&](const GpuMoment &moment) {
        return !moment.timeline || moment.timeline->reached()>=moment.value ||
            (ring!=FreeRing && moment.timeline->promised[ring]>=moment.value);
    };
    bool all=met({job->queue,job->value-1});
    for(unsigned i=0;i<job->waitCount();++i)all&=met(job->wait()[i]);
    return all?ring:unsigned(NotYet);
}

/* The one the CP is on, if it can be: there is no switch to wait for. */
unsigned GpuScheduler::freeRing() const
{
    const unsigned current=rings_->current();
    if(current!=GpuRings::Desktop && !lanes_[current].depth())return current;
    for(unsigned ring=1;ring<GpuRings::Count;++ring)if(!lanes_[ring].depth())return ring;
    return NotYet;
}

IOReturn GpuScheduler::emit(GpuJob *job,unsigned on)
{
    const IOReturn status=rings_->submit(on,job->context,job->ib(),job->skipped?0:job->ibs,&job->seq);
    if(status)return status;
    job->queue->promised[on]=job->value;
    for(unsigned i=0;i<job->signals;++i) {
        const GpuMoment &moment=job->signal()[i];
        if(moment.value>moment.timeline->promised[on])moment.timeline->promised[on]=moment.value;
    }
    job->queue->served=++placed_;
    {
        GpuHeld held(completion_);
        Lane &lane=lanes_[on];
        lane.owner=job->owner;
        if(!lane.running.first)lane.busy_since=GpuNow();
        lane.running.add(job);
        __atomic_fetch_add(&lane.jobs,1,__ATOMIC_RELAXED);
    }
    return kIOReturnSuccess;
}

IOReturn GpuScheduler::place(bool *placed,bool *ended)
{
    *placed=*ended=false;
    if(halted_)return kIOReturnSuccess;
    IOReturn status=kIOReturnSuccess;
    for(;;) {                                          /* a job placed can be what an earlier one waits for */
        GpuJob **best=nullptr;
        unsigned on=NotYet;
        /* The desktop's, then what needs a ring, the program that has had the least first, and only then more for the rings that have
         * work, for one that always got more would never be free. A program's queues take turns. */
        const auto sooner=[&](const GpuJob *job,unsigned ring) {
            if(!best)return true;
            const GpuJob *const than=*best;
            const auto kind=[](unsigned to) {return to==FreeRing?1:to==GpuRings::Desktop?0:2;};
            if(kind(ring)!=kind(on))return kind(ring)<kind(on);
            if(ring==FreeRing && job->owner!=than->owner)return used(job)<used(than);
            return job->queue->served<than->queue->served;
        };
        for(GpuJob **at=&pending_.first;*at;at=&(*at)->next)
            if(const unsigned ring=ringFor(*at);ring!=NotYet && sooner(*at,ring)) {best=at;on=ring;}
        if(!best)break;
        GpuJob *const job=*best,*const next=job->next;
        if(on==FreeRing) {
            if((on=freeRing())==NotYet)break;
            rings_->enter(on,used(job));
        }
        if((status=emit(job,on)))break;
        *best=next;
        if(!next)pending_.last=best;
        *placed=true;
    }
    *ended=complete();                                 /* a short one may have passed before it was on the list */
    return status==kIOReturnBusy?kIOReturnSuccess:status;   /* a full ring: its next completion places more */
}

/* Under completion_, as end(). */
void GpuScheduler::finish(GpuJob *job,unsigned ring)
{
    if(rings_->used(ring)>used(job))__atomic_store_n(&job->owner->used,rings_->used(ring),__ATOMIC_RELAXED);
    job->queue->run={job->seq,lanes_[ring].busy_since,GpuNow()};
    __atomic_fetch_sub(&lanes_[ring].jobs,1,__ATOMIC_RELAXED);
    end(job);
}
void GpuScheduler::end(GpuJob *job)
{
    GpuTimeline &queue=*job->queue;
    if(job->skipped && queue.faults.slots)queue.faults.slots->store(queue.faults.slot,job->value);
    queue.advance(job->value);
    for(unsigned i=0;i<job->signals;++i)job->signal()[i].timeline->advance(job->signal()[i].value);
    done_.add(job);
}

/* What a job only promises to reach is not enough: the pages change now. */
GpuJob **GpuScheduler::nextBind()
{
    for(GpuJob **at=&binds_.first;*at;at=&(*at)->next) {
        GpuJob *const job=*at;
        bool all=job->queue->reached()>=job->value-1;
        for(unsigned i=0;i<job->waitCount();++i)all&=job->wait()[i].timeline->reached()>=job->wait()[i].value;
        if(all)return at;
    }
    return nullptr;
}
GpuJob *GpuScheduler::takeBind()
{
    GpuJob **const at=nextBind();
    if(!at)return nullptr;
    GpuJob *const job=*at;
    if(!(*at=job->next))binds_.last=at;
    return job;
}
void GpuScheduler::bound(GpuJob *job)
{
    GpuHeld held(completion_);
    end(job);
}

GpuJob *GpuScheduler::abortUnplacedClosed()
{
    GpuJobList aborted;
    const auto drainList=[&](GpuJobList &list) {
        for(GpuJob **at=&list.first;*at;) {
            GpuJob *job=*at;
            if(__atomic_load_n(&job->owner->closed,__ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&job->marking,__ATOMIC_ACQUIRE)) {
                *at=job->next;
                if(!*at)list.last=at;
                job->skipped=true;
                aborted.add(job);
            } else {
                at=&job->next;
            }
        }
    };
    drainList(pending_);
    drainList(binds_);
    return aborted.take();
}

bool GpuScheduler::complete()
{
    rings_->look();
    GpuHeld held(completion_);
    bool any=false;
    for(unsigned ring=0;ring<GpuRings::Count;++ring) {
        Lane &lane=lanes_[ring];
        const uint32_t fence=rings_->completed(ring);
        for(;lane.running.first && passed(fence,lane.running.first->seq);any=true)finish(lane.running.pop(),ring);
    }
    return any;
}

bool GpuScheduler::ran(const GpuMoment &moment,GpuRun *run)
{
    GpuHeld held(completion_);
    if(moment.timeline->value!=moment.value)return false;
    *run=moment.timeline->run;
    return true;
}

GpuJob *GpuScheduler::takeDone()
{
    GpuHeld held(completion_);
    return done_.take();
}

bool GpuScheduler::tick()
{
    if(halted_)return true;
    const unsigned current=rings_->current();
    {
        GpuHeld held(completion_);
        bool alone=true;
        for(unsigned ring=0;ring<GpuRings::Count;++ring) {
            Lane &lane=lanes_[ring];
            const GpuJob *const job=lane.running.first;
            alone&=ring==current?job && job->seq==lane.ticked:!job;
            lane.ticked=job?job->seq:0;
        }
        if(!alone)return true;
        halted_=lanes_[current].running.first->skipped;
    }
    if(halted_)return false;
    if(rings_->singleRing())return true;
    uint32_t seq;
    return !rings_->submit(current==GpuRings::Desktop?1u:unsigned(GpuRings::Desktop),0,nullptr,0,&seq);
}

GpuJob *GpuScheduler::rewind(bool blame,Replay &replay)
{
    complete();
    GpuJob *skipped=nullptr,*rest;
    {
        GpuHeld held(completion_);
        const unsigned current=rings_->current();
        GpuJobList back;
        if(GpuJob *first=lanes_[current].running.first;first && (blame || first->stood)) {
            skipped=lanes_[current].running.pop();
            skipped->skipped=true;
            finish(skipped,current);
        } else if(first)first->stood=true;
        for(Lane &lane:lanes_) {back.add(lane.running);lane.jobs=0;}
        rest=back.first;
    }
    replay={};
    if(skipped)for(unsigned i=0;i<skipped->signals;++i)skipped->signal()[i].timeline->forget();
    GpuJob **last=&rest;
    for(GpuJob *job=rest;job;job=job->next) {
        if(!job->skipped) {
            if(!skipped || job->owner!=skipped->owner)++replay.others;
            else if(job->queue!=skipped->queue)++replay.siblings;
        }
        last=&job->next;
        job->queue->forget();
        for(unsigned i=0;i<job->signals;++i)job->signal()[i].timeline->forget();
    }
    if(rest) {
        *last=pending_.first;
        if(!pending_.first)pending_.last=last;
        pending_.first=rest;
    }
    return skipped;
}
