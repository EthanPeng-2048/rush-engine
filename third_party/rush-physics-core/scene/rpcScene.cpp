//--------------------------------------------------------------------------------------------------
/**
@file	rpcScene.h

@author	Randy Gaul
@date	10/10/2014

	Copyright (c) 2014 Randy Gaul http://www.randygaul.net

	This software is provided 'as-is', without any express or implied
	warranty. In no event will the authors be held liable for any damages
	arising from the use of this software.

	Permission is granted to anyone to use this software for any purpose,
	including commercial applications, and to alter it and redistribute it
	freely, subject to the following restrictions:
	  1. The origin of this software must not be misrepresented; you must not
	     claim that you wrote the original software. If you use this software
	     in a product, an acknowledgment in the product documentation would be
	     appreciated but is not required.
	  2. Altered source versions must be plainly marked as such, and must not
	     be misrepresented as being the original software.
	  3. This notice may not be removed or altered from any source distribution.
*/
//--------------------------------------------------------------------------------------------------

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <chrono>

#include "rpcScene.h"
#include "../dynamics/rpcBody.h"
#include "../dynamics/rpcIsland.h"
#include "../dynamics/rpcContact.h"
#include "../dynamics/rpcContactSolver.h"
#include "../collision/rpcBox.h"
#include "../common/rpcWorkerPool.h"
#include "../broadphase/rpcStaticGrid.h"
#include "../broadphase/rpcDynamicSweep.h"
#include "../broadphase/rpcDynamicTreeRayIndex.h"

namespace {

using StatsClock = std::chrono::steady_clock;

double ElapsedMs( StatsClock::time_point from, StatsClock::time_point to )
{
	return std::chrono::duration<double, std::milli>( to - from ).count( );
}

}  // namespace

//--------------------------------------------------------------------------------------------------
// rpcScene
//--------------------------------------------------------------------------------------------------
rpcScene::rpcScene( r32 dt, const rpcVec3& gravity, i32 iterations )
	: m_contactManager( &m_stack )
	, m_boxAllocator( sizeof( rpcBox ), 256 )
	, m_bodyCount( 0 )
	, m_dynamicCount( 0 )
	, m_contactPeak( 0 )
	, m_bodyList( NULL )
	, m_gravity( gravity )
	, m_dt( dt )
	, m_iterations( iterations )
	, m_newBox( false )
	, m_allowSleep( true )
	, m_enableFriction( true )
	, m_parallelIslands( false )
	, m_workers( NULL )
	, m_boxUidCounter( 0 )
	, m_bodyUidCounter( 0 )
	, m_contactRefresh( 1 )
	, m_substep( 0 )
	, m_islandCount( 0 )
	, m_islandsValid( false )
	, m_deepStats( false )
	, m_statsEnabled( false )
	, m_stats( )
	, m_rayStrategy( rpcRayStrategy::Tree )
	, m_staticRayIndex( NULL )
	, m_dynamicRayIndex( NULL )
{
	InitRayIndexes( rpcSceneConfig( dt ) );
}

//--------------------------------------------------------------------------------------------------
rpcScene::rpcScene( const rpcSceneConfig& config )
	: m_contactManager( &m_stack )
	, m_boxAllocator( sizeof( rpcBox ), 256 )
	, m_bodyCount( 0 )
	, m_dynamicCount( 0 )
	, m_contactPeak( 0 )
	, m_bodyList( NULL )
	, m_gravity( config.gravity )
	, m_dt( config.dt )
	, m_iterations( config.iterations )
	, m_newBox( false )
	, m_allowSleep( true )
	, m_enableFriction( true )
	, m_parallelIslands( false )
	, m_workers( NULL )
	, m_boxUidCounter( 0 )
	, m_bodyUidCounter( 0 )
	, m_contactRefresh( 1 )
	, m_substep( 0 )
	, m_islandCount( 0 )
	, m_islandsValid( false )
	, m_deepStats( false )
	, m_statsEnabled( false )
	, m_stats( )
	, m_rayStrategy( config.rayStrategy )
	, m_staticRayIndex( NULL )
	, m_dynamicRayIndex( NULL )
{
	InitRayIndexes( config );
	m_contactManager.SetNewContactBudget( config.newContactsPerStep );
	SetContactRefreshSubsteps( config.contactRefreshSubsteps );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::InitRayIndexes( const rpcSceneConfig& config )
{
	ShutdownRayIndexes( );

	// Injected accelerators take precedence: the scene only ever talks to the
	// rpcRayIndex interface, so a different implementation changes nothing else.
	if ( config.rayFactory )
	{
		m_rayStrategy = rpcRayStrategy::Indexed;
		m_staticRayIndex = config.rayFactory->CreateStaticIndex( config.staticGridCell );
		m_dynamicRayIndex = config.rayFactory->CreateDynamicIndex( this );
		return;
	}

	if ( config.rayStrategy != rpcRayStrategy::Indexed )
		return;

	m_rayStrategy = rpcRayStrategy::Indexed;
	m_staticRayIndex = new rpcStaticGrid( config.staticGridCell );
	// Dynamic side: a dedicated BVH scales with the population, the linear sweep
	// is kept for small scenes and as the reference implementation. Note that a
	// *populated* dynamic index costs real time — leaving dynamic shapes out of
	// the query path entirely (the bug fixed alongside this comment) measured
	// ~2x cheaper, but it silently made every ray blind to other vehicles.
	m_dynamicRayIndex = config.dynamicRay == rpcDynamicRay::Tree
	                        ? static_cast<rpcRayIndex*>( new rpcDynamicTreeRayIndex( ) )
	                        : static_cast<rpcRayIndex*>( new rpcDynamicSweep( this ) );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::ShutdownRayIndexes( )
{
	delete m_staticRayIndex;
	delete m_dynamicRayIndex;
	m_staticRayIndex = NULL;
	m_dynamicRayIndex = NULL;
}

//--------------------------------------------------------------------------------------------------
// Which ray index owns a shape: static geometry lives in the grid, dynamic
// shapes in the moving index. Both are NULL under the Tree strategy, where the
// broadphase BVH answers every ray and no per-shape proxy hook is needed.
rpcRayIndex* rpcScene::RayIndexForBox( const rpcBox* box ) const
{
	if ( !box->body )
		return NULL;

	// Mesh proxies are pair-routing handles only. Their extents are the whole
	// map, so registering them in the ray grid would insert a map-sized AABB
	// into every cell — and the box ray test would report the map's ceiling.
	if ( box->meshMaterial >= 0 )
		return NULL;
	return ( box->body->m_flags & rpcBody::eStatic ) ? m_staticRayIndex : m_dynamicRayIndex;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::RegisterBoxProxy( rpcBox* box, const rpcAABB& fatAabb )
{
	if ( rpcRayIndex* index = RayIndexForBox( box ) )
		index->Add( box, fatAabb );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::UnregisterBoxProxy( rpcBox* box )
{
	if ( rpcRayIndex* index = RayIndexForBox( box ) )
		index->Remove( box );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::UpdateBoxProxy( rpcBox* box, const rpcAABB& fatAabb )
{
	// The body proxy sync already decided this shape left its margin (the same
	// containment test drives the broadphase tree), so the owning index only
	// has to re-file it.
	if ( rpcRayIndex* index = RayIndexForBox( box ) )
		index->Update( box, fatAabb );
}

//--------------------------------------------------------------------------------------------------
rpcScene::~rpcScene( )
{
	ShutdownRayIndexes( );
	Shutdown( );
	// m_workers is the process-wide shared singleton (rpcWorkerPool::Shared)
	// — it outlives every scene and must never be deleted here.
}

//--------------------------------------------------------------------------------------------------
void rpcScene::Step( )
{
	StatsClock::time_point mark;
	if ( m_statsEnabled )
		mark = StatsClock::now( );
	const StatsClock::time_point stepStart = mark;

	// TGS: collision detection (pair generation + narrowphase) runs once per
	// detect interval; the solver below runs every substep. Contacts found at
	// the last detection stay valid in between because they are stored as
	// per-body local anchors (see rpcContact).
	const bool detect = ( m_substep == 0 );
	if ( ++m_substep >= m_contactRefresh )
		m_substep = 0;

	if ( m_newBox && detect )
	{
		m_contactManager.m_broadphase.UpdatePairs( );
		m_newBox = false;
	}

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.broadphaseMs = ElapsedMs( mark, now );
		mark = now;
	}

	i32 pruned = 0;
	if ( detect )
		m_contactManager.TestCollisions( );
	else
		// Keep the contact graph honest between detection passes: constraints
		// whose anchors have opened up are dropped, so they stop bridging
		// bodies into one giant island.
		pruned = m_contactManager.PruneSeparatedContacts( );

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.narrowphaseMs = ElapsedMs( mark, now );
		mark = now;
	}

	// Reuse the island topology from the previous step unless the contact graph
	// can have changed: a detection pass, a new shape, or a constraint that was
	// pruned (its island slice would otherwise point at a freed constraint).
	SolveIslands( detect || m_newBox || pruned > 0 );
	SyncAndFind( detect );

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.stepMs = ElapsedMs( stepStart, now );
		m_stats.syncMs = ElapsedMs( mark, now ) - m_stats.islandBuildMs - m_stats.islandSolveMs;
	}
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SolveIslands( bool rebuild )
{
	// Batch path: build every island up front, then solve (serial or across
	// the worker pool — bit-identical numerics, islands share no writable
	// state). Static track bodies never size the pools, so steady-state
	// solving allocates and clears nothing.
	SolveIslandsBatched( rebuild );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SolveIslandsBatched( bool rebuild )
{
	StatsClock::time_point mark;
	if ( m_statsEnabled )
		mark = StatsClock::now( );

	// Island body lists are built one island at a time into the scratch
	// buffers, then copied into the step pools at exact offsets. Only the
	// largest single island has to fit the scratch, so both buffers size
	// against the scene itself.
	m_contactPeak = rpcMax( m_contactPeak, m_contactManager.m_contactCount );
	EnsureScratch( (size_t)m_bodyCount, (size_t)rpcMax( 1, m_contactPeak ) );
	EnsurePools( 0, 0 );

	const size_t maxIslands = (size_t)rpcMax( 1, m_dynamicCount );
	if ( m_dfsStack.size( ) < (size_t)m_bodyCount )
		m_dfsStack.resize( (size_t)m_bodyCount );
	if ( m_islands.size( ) < maxIslands )
		m_islands.resize( maxIslands );
	if ( m_slices.size( ) < maxIslands )
		m_slices.resize( maxIslands );

	i32 islandCount = m_islandsValid ? m_islandCount : 0;

	if ( rebuild || !m_islandsValid )
	{
		// island build (shared statics must re-join later islands), so they
		// never leak across steps — clearing them here would walk 6000+ track
		// bodies per step for nothing. Iterate the dense dynamic list: walking
		// m_bodyList would touch every static body's header (296 B apart, scattered
		// by the heap) just to skip it — measured as ~0.1 ms/substep on a track.
		for ( rpcBody* body : m_dynamicBodies )
			body->m_flags &= ~rpcBody::eIsland;

		m_contactPeak = rpcMax( m_contactPeak, m_contactManager.m_contactCount );

		// Build every island and Initialize() right away: Initialize snapshots
		// body->m_islandIndex, which a shared static body would overwrite if the
		// islands were built first and initialized later. Seeds come from the dense
		// dynamic list — statics can never seed an island, so iterating them only
		// costs cache misses walking the linked body list.
		islandCount = 0;
		for ( rpcBody* seed : m_dynamicBodies )
		{
			// Seed cannot be apart of an island already
			if ( seed->m_flags & rpcBody::eIsland )
				continue;

			// Seed must be awake
			if ( !(seed->m_flags & rpcBody::eAwake) )
				continue;

			BuildAndAppendIsland( seed, islandCount );
			++islandCount;
		}

		m_islandCount = islandCount;
		m_islandsValid = true;
	}
	else
	{
		// Cached topology: the contact graph is unchanged since the last
		// detection pass, so only the per-substep state (velocities, anchors,
		// world inertia) has to be refreshed. Rebuilding the DFS + slices here
		// was 0.41 ms/substep in a 120-car crush — 3.3 ms per frame at 480 Hz.
		for ( i32 i = 0; i < islandCount; ++i )
			m_islands[ (size_t)i ].Initialize( );
	}

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.islandBuildMs = ElapsedMs( mark, now );
		mark = now;
	}

	// Solve all islands. Parallel and serial execution are bit-identical:
	// islands share no writable state (static bodies are only read in
	// rpcIsland::Solve). Gate on workload: tiny batches lose more to
	// synchronization than they gain (16-car grids stay serial). The pool is
	// the process-wide singleton — never created on this hot path.
	if ( !m_parallelIslands || !m_workers )
	{
		for ( i32 i = 0; i < islandCount; ++i )
			m_islands[ (size_t)i ].Solve( );
	}
	else
	{
		const i32 workers = (i32)m_workers->WorkerCount( ) + 1;
		if ( islandCount < 4 * workers )
		{
			for ( i32 i = 0; i < islandCount; ++i )
				m_islands[ (size_t)i ].Solve( );
		}
		else
		{
			m_workers->Run( rpcSolveIslandTask, this, islandCount );
		}
	}

	if ( m_statsEnabled )
	{
		m_stats.islandSolveMs = ElapsedMs( mark, StatsClock::now( ) );
		CollectStats( islandCount );
	}
}

//--------------------------------------------------------------------------------------------------
void rpcScene::CollectStats( i32 islands )
{
	// O(1) counters: safe to run every timed substep.
	m_stats.contacts = m_contactManager.m_contactCount;
	m_stats.islands = islands;
	m_stats.poolContactStates = m_poolContactStates.capacity( );
	m_stats.poolBytes = m_poolContactStates.capacity( ) * sizeof( rpcContactConstraintState ) +
	                    m_poolVelocities.capacity( ) * sizeof( rpcVelocityState ) +
	                    m_poolBodies.capacity( ) * sizeof( rpcBody* ) +
	                    m_poolContacts.capacity( ) * sizeof( rpcContactConstraint* );

	// Deep counters walk the contact list and every dynamic body — measured at
	// ~0.12 ms/substep on a 120-car track, which would show up as time that no
	// stage owns. Opt-in only (SetDeepStats), never on the benchmark path.
	if ( !m_deepStats )
		return;

	i32 points = 0;
	for ( const rpcContactConstraint* c = m_contactManager.m_contactList; c; c = c->next )
	{
		if ( c->m_flags & rpcContactConstraint::eColliding )
			points += c->manifold.contactCount;
	}

	i32 awake = 0;
	for ( rpcBody* body : m_dynamicBodies )
	{
		if ( body->IsAwake( ) )
			++awake;
	}

	m_stats.contactPoints = points;
	m_stats.awakeBodies = awake;
}

//--------------------------------------------------------------------------------------------------
// Pools grow ×2 and never shrink, so steady state allocates nothing. Growth
// invalidates every island's spans, hence the re-point pass.
void rpcScene::EnsureScratch( size_t bodies, size_t contacts )
{
	if ( m_scratchBodies.size( ) < bodies )
		m_scratchBodies.resize( bodies );
	if ( m_scratchContacts.size( ) < contacts )
		m_scratchContacts.resize( contacts );
}

//--------------------------------------------------------------------------------------------------
// Pools grow ×2 and never shrink, so steady state allocates nothing. Growth
// invalidates every island's spans, hence the re-point pass. resize() (not
// reserve()) keeps size() == usable length, so the span writes stay legal.
void rpcScene::EnsurePools( size_t bodies, size_t contacts )
{
	bool moved = false;
	const auto grow = [&moved]( auto& pool, size_t need ) {
		if ( pool.size( ) < need )
		{
			pool.resize( need * 2 );
			moved = true;
		}
	};
	grow( m_poolBodies, bodies );
	grow( m_poolVelocities, bodies );
	grow( m_poolContacts, contacts );
	grow( m_poolContactStates, contacts );

	if ( !moved )
		return;

	// Every island built so far points into the old buffers: re-attach from
	// the recorded offsets (contents survive the move).
	for ( size_t i = 0; i < m_slices.size( ); ++i )
	{
		if ( m_slices[ i ].bodyCount == 0 && m_slices[ i ].contactCount == 0 )
			continue;
		PointIsland( (i32)i );
	}
}

//--------------------------------------------------------------------------------------------------
void rpcScene::PointIsland( i32 index )
{
	const IslandSlice& slice = m_slices[ (size_t)index ];
	rpcIsland& island = m_islands[ (size_t)index ];
	island.Reset( std::span<rpcBody*>( m_poolBodies.data( ) + slice.bodyFirst, slice.bodyCount ),
	              std::span<rpcVelocityState>( m_poolVelocities.data( ) + slice.bodyFirst, slice.bodyCount ),
	              std::span<rpcContactConstraint*>( m_poolContacts.data( ) + slice.contactFirst, slice.contactCount ),
	              std::span<rpcContactConstraintState>( m_poolContactStates.data( ) + slice.contactFirst, slice.contactCount ),
	              m_dt, m_gravity, m_iterations, m_allowSleep, m_enableFriction );
	// Reset re-arms the counts; restore what the build already produced.
	island.m_bodyCount = (i32)slice.bodyCount;
	island.m_contactCount = (i32)slice.contactCount;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::BuildAndAppendIsland( rpcBody* seed, i32 index )
{
	// Build one island into the scratch buffers, then copy it into the step
	// pools at the exact offset. Sizing the pools by islands × scene caps
	// (the previous scheme) multiplied every pool by the dynamic-body count:
	// a car pile-up with tens of thousands of contacts reserved gigabytes.
	rpcIsland scratch;
	scratch.Reset( std::span<rpcBody*>( m_scratchBodies.data( ), m_scratchBodies.size( ) ),
	               std::span<rpcVelocityState>( ),
	               std::span<rpcContactConstraint*>( m_scratchContacts.data( ), m_scratchContacts.size( ) ),
	               std::span<rpcContactConstraintState>( ), m_dt, m_gravity, m_iterations,
	               m_allowSleep, m_enableFriction );
	BuildIsland( seed, scratch, m_dfsStack.data( ), (i32)m_dfsStack.size( ) );

	const size_t bodyFirst = index == 0 ? 0 : m_slices[ (size_t)index - 1 ].bodyFirst +
	                                             m_slices[ (size_t)index - 1 ].bodyCount;
	const size_t contactFirst = index == 0 ? 0 : m_slices[ (size_t)index - 1 ].contactFirst +
	                                                m_slices[ (size_t)index - 1 ].contactCount;
	const size_t bodyCount = (size_t)scratch.m_bodyCount;
	const size_t contactCount = (size_t)scratch.m_contactCount;

	EnsurePools( bodyFirst + bodyCount, contactFirst + contactCount );

	if ( bodyCount )
		std::memcpy( m_poolBodies.data( ) + bodyFirst, scratch.m_bodies.data( ),
		             bodyCount * sizeof( rpcBody* ) );
	if ( contactCount )
		std::memcpy( m_poolContacts.data( ) + contactFirst, scratch.m_contacts.data( ),
		             contactCount * sizeof( rpcContactConstraint* ) );

	m_slices[ (size_t)index ] = { bodyFirst, bodyCount, contactFirst, contactCount };
	PointIsland( index );

	rpcIsland& island = m_islands[ (size_t)index ];

	// Clear the static-body island flags right away: a shared static body
	// (ground, walls) must be re-joinable by later islands, otherwise its
	// m_islandIndex stays stale and Solve() indexes out of bounds. Keep
	// Initialize() before the next island overwrites those indices.
	for ( i32 i = 0; i < island.m_bodyCount; ++i )
	{
		rpcBody* body = island.m_bodies[ i ];
		if ( body->m_flags & rpcBody::eStatic )
			body->m_flags &= ~rpcBody::eIsland;
	}
	island.Initialize( );
}

//--------------------------------------------------------------------------------------------------
// Island-solve worker task (D9): one island per task. Islands are disjoint
// body sets; static bodies appear in several islands but rpcIsland::Solve
// only reads them. Bit-identical to serial solving.
void rpcSolveIslandTask( i32 index, void* arg )
{
	rpcScene* scene = (rpcScene*)arg;
	rpcIsland& island = scene->m_islands[ (size_t)index ];
	island.Solve( );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::BuildIsland( rpcBody* seed, rpcIsland& island, rpcBody** stack, i32 stackSize )
{
	i32 stackCount = 0;
	stack[ stackCount++ ] = seed;

	// Mark seed as apart of island
	seed->m_flags |= rpcBody::eIsland;

	// Perform DFS on constraint graph
	while( stackCount > 0 )
	{
		// Decrement stack to implement iterative backtracking
		rpcBody *body = stack[ --stackCount ];
		island.Add( body );

		// Awaken all bodies connected to the island
		body->SetToAwake( );

		// Do not search across static bodies to keep island
		// formations as small as possible, however the static
		// body itself should be apart of the island in order
		// to properly represent a full contact
		if ( body->m_flags & rpcBody::eStatic )
			continue;

		// Search all contacts connected to this body
		rpcContactEdge* contacts = body->m_contactList;
		for ( rpcContactEdge* edge = contacts; edge; edge = edge->next )
		{
			rpcContactConstraint *contact = edge->constraint;

			// Skip contacts that have been added to an island already
			if ( contact->m_flags & rpcContactConstraint::eIsland )
				continue;

			// Can safely skip this contact if it didn't actually collide with anything
			if ( !(contact->m_flags & rpcContactConstraint::eColliding) )
				continue;

			// Skip sensors
			if ( contact->A->sensor || contact->B->sensor )
				continue;

			// Mark island flag and add to island
			contact->m_flags |= rpcContactConstraint::eIsland;
			island.Add( contact );

			// Attempt to add the other body in the contact to the island
			// to simulate contact awakening propogation
			rpcBody* other = edge->other;
			if ( other->m_flags & rpcBody::eIsland )
				continue;

			assert( stackCount < stackSize );

			stack[ stackCount++ ] = other;
			other->m_flags |= rpcBody::eIsland;
		}
	}
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SyncAndFind( bool detect )
{
	StatsClock::time_point mark;
	if ( m_statsEnabled )
		mark = StatsClock::now( );
	const StatsClock::time_point syncStart = mark;

	// Update the broadphase AABBs (dynamic bodies only; the dense list avoids
	// touching every static body's cache line just to skip it).
	for ( rpcBody* body : m_dynamicBodies )
		body->SynchronizeProxies( );

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.proxyMs = ElapsedMs( mark, now );
		mark = now;
	}

	// Pair generation runs EVERY substep even under TGS: skipping it only lets the
	// move buffer accumulate, which makes the next detection step that much
	// heavier (measured: 4x the moved proxies and 4x the peak). It is the cheap
	// half of collision detection; the narrowphase below is the expensive half.
	m_contactManager.FindNewContacts( );

	if ( m_statsEnabled )
	{
		const StatsClock::time_point now = StatsClock::now( );
		m_stats.pairMs = ElapsedMs( mark, now );
		// Same step as the timings above: the move buffer was just consumed.
		m_stats.movedProxies = m_contactManager.m_broadphase.MoveCount( );
		m_stats.pairsProduced = m_contactManager.m_broadphase.PairCount( );
		m_stats.newContacts = m_contactManager.NewContactsThisStep( );
		m_stats.deferredPairs = m_contactManager.DeferredPairs( );
	}

	// Clear all forces — dynamic bodies only: static bodies never receive
	// forces (L2 applies forces to vehicles), and the dense list keeps this
	// walk off the static bodies' cache lines.
	for ( rpcBody* body : m_dynamicBodies )
	{
		rpcIdentity( body->m_force );
		rpcIdentity( body->m_torque );
	}
	if ( m_statsEnabled )
	{
		m_stats.syncMs = ElapsedMs( syncStart, StatsClock::now( ) );
		m_stats.forceMs = m_stats.syncMs - m_stats.proxyMs - m_stats.pairMs;
	}
}

//--------------------------------------------------------------------------------------------------
rpcBody* rpcScene::CreateBody( const rpcBodyDef& def )
{
	rpcBody* body = (rpcBody*)m_heap.Allocate( sizeof( rpcBody ) );
	// Heap exhausted: never placement-new onto NULL (that was the dense-map
	// 0xC0000005). Callers (rpc_impl) already treat NULL as a hard error.
	if ( !body )
		return NULL;
	new (body) rpcBody( def, this );

	// Add body to scene bodyList
	body->m_prev = NULL;
	body->m_next = m_bodyList;

	if ( m_bodyList )
		m_bodyList->m_prev = body;

	m_bodyList = body;
	++m_bodyCount;
	if ( !( body->m_flags & rpcBody::eStatic ) )
	{
		++m_dynamicCount;
		m_dynamicBodies.push_back( body );
	}

	return body;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::RemoveBody( rpcBody* body )
{
	assert( m_bodyCount > 0 );

	m_contactManager.RemoveContactsFromBody( body );

	body->RemoveAllBoxes( );

	// Remove body from scene bodyList
	if ( body->m_next )
		body->m_next->m_prev = body->m_prev;

	if ( body->m_prev )
		body->m_prev->m_next = body->m_next;

	if ( body == m_bodyList )
		m_bodyList = body->m_next;

	--m_bodyCount;
	if ( !( body->m_flags & rpcBody::eStatic ) )
	{
		--m_dynamicCount;
		for ( size_t i = 0; i < m_dynamicBodies.size( ); ++i )
		{
			if ( m_dynamicBodies[ i ] == body )
			{
				m_dynamicBodies[ i ] = m_dynamicBodies.back( );
				m_dynamicBodies.pop_back( );
				break;
			}
		}
	}

	m_heap.Free( body );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::RemoveAllBodies( )
{
	rpcBody* body = m_bodyList;

	while ( body )
	{
		rpcBody* next = body->m_next;

		body->RemoveAllBoxes( );

		m_heap.Free( body );

		body = next;
	}

	m_bodyList = NULL;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetAllowSleep( bool allowSleep )
{
	m_allowSleep = allowSleep;

	if ( !allowSleep )
	{
		for ( rpcBody* body = m_bodyList; body; body = body->m_next )
			body->SetToAwake( );
	}
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetIterations( i32 iterations )
{
	m_iterations = rpcMax( 1, iterations );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetEnableFriction( bool enabled )
{
	m_enableFriction = enabled;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetParallelIslands( bool enabled )
{
	if ( m_parallelIslands == enabled )
		return;
	m_parallelIslands = enabled;
	// The pool is the process-wide shared singleton (created at startup,
	// never resized/torn down); the flag just switches its use on/off.
	m_workers = enabled ? &rpcWorkerPool::Shared( ) : NULL;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::Render( rpcRender* render ) const
{
	rpcBody* body = m_bodyList;

	while ( body )
	{
		body->Render( render );
		body = body->m_next;
	}

	m_contactManager.RenderContacts( render );
	//m_contactManager.m_broadphase.m_tree.Render( render );
}

//--------------------------------------------------------------------------------------------------
const rpcVec3 rpcScene::GetGravity( ) const
{
	return m_gravity;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetGravity( const rpcVec3& gravity )
{
	m_gravity = gravity;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::Shutdown( )
{
	// Mesh proxies hold pointers into the mesh entries: drop those first, before
	// the bodies (and their boxes) go away.
	ClearTriMeshes( );
	RemoveAllBodies( );

	m_boxAllocator.Clear( );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::SetContactListener( rpcContactListener* listener )
{
	m_contactManager.m_contactListener = listener;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::QueryAABB( rpcQueryCallback *cb, const rpcAABB& aabb ) const
{
	struct SceneQueryWrapper
	{
		bool TreeCallBack( i32 id )
		{
			rpcAABB aabb;
			rpcBox *box = (rpcBox *)broadPhase->m_tree.GetUserData( id );

			box->ComputeAABB( box->body->GetTransform( ), &aabb );

			if ( rpcAABBtoAABB( m_aabb, aabb ) )
			{
				return cb->ReportShape( box );
			}

			return true;
		}

		rpcQueryCallback *cb;
		const rpcBroadPhase *broadPhase;
		rpcAABB m_aabb;
	};

	SceneQueryWrapper wrapper;
	wrapper.m_aabb = aabb;
	wrapper.broadPhase = &m_contactManager.m_broadphase;
	wrapper.cb = cb;
	m_contactManager.m_broadphase.m_tree.Query( &wrapper, aabb );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::QueryPoint( rpcQueryCallback *cb, const rpcVec3& point ) const
{
	struct SceneQueryWrapper
	{
		bool TreeCallBack( i32 id )
		{
			rpcBox *box = (rpcBox *)broadPhase->m_tree.GetUserData( id );

			if ( box->TestPoint( box->body->GetTransform( ), m_point ) )
			{
				cb->ReportShape( box );
			}

			return true;
		}

		rpcQueryCallback *cb;
		const rpcBroadPhase *broadPhase;
		rpcVec3 m_point;
	};

	SceneQueryWrapper wrapper;
	wrapper.m_point = point;
	wrapper.broadPhase = &m_contactManager.m_broadphase;
	wrapper.cb = cb;
	const r32 k_fattener = r32( 0.5 );
	rpcVec3 v( k_fattener, k_fattener, k_fattener );
	rpcAABB aabb;
	aabb.min = point - v;
	aabb.max = point + v;
	m_contactManager.m_broadphase.m_tree.Query( &wrapper, aabb );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::RayCast( rpcQueryCallback *cb, rpcRaycastData& rayCast, const rpcBody* ignore ) const
{
	// Indexed strategy: static geometry (grid) answers the common case — the
	// suspension ray hits the road under the wheel — and its hit tightens
	// rayCast.t before the dynamic pass, which then prunes against it.
	if ( m_rayStrategy == rpcRayStrategy::Indexed && m_staticRayIndex && m_dynamicRayIndex )
	{
		m_staticRayIndex->Raycast( cb, rayCast );
		m_dynamicRayIndex->Raycast( cb, rayCast );
		RaycastMeshes( cb, rayCast, ignore );
		return;
	}

	struct SceneQueryWrapper
	{
		bool TreeCallBack( i32 id )
		{
			rpcBox *box = (rpcBox *)broadPhase->m_tree.GetUserData( id );

			if ( box->Raycast( box->body->GetTransform( ), m_rayCast ) )
			{
				return cb->ReportShape( box );
			}

			return true;
		}

		rpcQueryCallback *cb;
		const rpcBroadPhase *broadPhase;
		rpcRaycastData *m_rayCast;
	};
	
	SceneQueryWrapper wrapper;
	wrapper.m_rayCast = &rayCast;
	wrapper.broadPhase = &m_contactManager.m_broadphase;
	wrapper.cb = cb;
	m_contactManager.m_broadphase.m_tree.Query( &wrapper, rayCast );
	RaycastMeshes( cb, rayCast, ignore );
}


//--------------------------------------------------------------------------------------------------
// Heap-owned (rpcBox::mesh points into it, so the storage must never move).
struct rpcScene::TriMeshEntry
{
	rpcTriMesh mesh;
	std::vector<rpcBox*> proxies;   // indexed by material
};

//--------------------------------------------------------------------------------------------------
// Triangle meshes answer LAST, exactly like one more shape: the mesh writes the
// ray's toi/normal only when it beat the current best, and the callback still
// picks the closest across shapes. Reporting the material's proxy box means the
// caller gets the right surface class / friction without knowing about meshes.
void rpcScene::RaycastMeshes( rpcQueryCallback* cb, rpcRaycastData& rayCast,
                             const rpcBody* ignore ) const
{
	for ( size_t m = 0; m < m_meshes.size( ); ++m )
	{
		const TriMeshEntry* entry = m_meshes[ m ];
		i32 material = 0;

		if ( !entry->mesh.Raycast( &rayCast, &material ) )
			continue;

		if ( material < 0 || (size_t)material >= entry->proxies.size( ) )
			continue;

		rpcBox* proxy = entry->proxies[ (size_t)material ];

		if ( !proxy || proxy->body == ignore )
			continue;

		cb->ReportShape( proxy );
	}
}


//--------------------------------------------------------------------------------------------------
bool rpcScene::SphereContact( const rpcVec3& center, r32 radius, const rpcBody* ignore,
                             SphereHit* out ) const
{
	bool found = false;
	r32 deepest = RPC_R32_MAX;

	// Meshes first (the ground), then boxes. Both report their own shape so the
	// caller can read userData / friction without knowing which answered.
	for ( size_t m = 0; m < m_meshes.size( ); ++m )
	{
		const TriMeshEntry* entry = m_meshes[ m ];
		rpcTriMesh::Hit hit;
		i32 material = 0;

		if ( !entry->mesh.SphereContact( center, radius, &hit, &material ) )
			continue;

		if ( material < 0 || (size_t)material >= entry->proxies.size( ) )
			continue;

		rpcBox* proxy = entry->proxies[ (size_t)material ];

		if ( !proxy || proxy->body == ignore )
			continue;

		if ( hit.separation >= deepest )
			continue;

		deepest = hit.separation;
		found = true;
		out->point = hit.point;
		out->normal = hit.normal;
		out->separation = hit.separation;
		out->shape = proxy;
		out->body = proxy->body;
	}

	struct SphereBoxQuery : public rpcQueryCallback
	{
		const rpcBody* ignore;
		rpcVec3 center;
		r32 radius;
		bool found;
		r32 deepest;
		SphereHit* out;

		bool ReportShape( rpcBox* box ) override
		{
			// Mesh proxies hold the map-sized bounds, not geometry.
			if ( box->meshMaterial >= 0 )
				return true;

			if ( box->body == ignore )
				return true;

			rpcVec3 normal;
			rpcVec3 point;
			r32 separation;

			if ( !box->SphereContact( box->body->GetTransform( ), center, radius, &normal, &point,
			                         &separation ) )
				return true;

			if ( separation >= deepest )
				return true;

			deepest = separation;
			found = true;
			out->point = point;
			out->normal = normal;
			out->separation = separation;
			out->shape = box;
			out->body = box->body;
			return true;
		}
	};

	SphereBoxQuery boxQuery;
	boxQuery.ignore = ignore;
	boxQuery.center = center;
	boxQuery.radius = radius;
	boxQuery.found = false;
	boxQuery.deepest = deepest;
	boxQuery.out = out;

	rpcAABB bounds;
	bounds.min = center - rpcVec3( radius, radius, radius );
	bounds.max = center + rpcVec3( radius, radius, radius );
	QueryAABB( &boxQuery, bounds );

	found = found || boxQuery.found;
	return found;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::AddTriMesh( const rpcTriMeshDesc& desc )
{
	TriMeshEntry* entry = new TriMeshEntry( );

	if ( !entry->mesh.Build( desc ) )
	{
		delete entry;
		return;
	}

	// One static body per mesh; one invisible proxy box per material. Static so
	// nothing ever integrates it, and its transform stays identity because the
	// triangles are already in world space.
	rpcBodyDef bodyDef;
	bodyDef.bodyType = eStaticBody;
	bodyDef.position = rpcVec3( r32( 0.0 ), r32( 0.0 ), r32( 0.0 ) );
	bodyDef.userData = NULL;
	rpcBody* body = CreateBody( bodyDef );

	if ( !body )
	{
		delete entry;
		return;
	}

	const rpcAABB& bounds = entry->mesh.Bounds( );
	const rpcVec3 center = ( bounds.min + bounds.max ) * r32( 0.5 );
	rpcVec3 size = bounds.max - bounds.min;
	size.x = rpcMax( size.x, r32( 1.0 ) );
	size.y = rpcMax( size.y, r32( 1.0 ) );
	size.z = rpcMax( size.z, r32( 1.0 ) );

	const i32 materials = entry->mesh.MaterialCount( );
	entry->proxies.resize( (size_t)materials, NULL );

	for ( i32 m = 0; m < materials; ++m )
	{
		rpcBoxDef boxDef;
		rpcTransform local;
		local.position = center;
		rpcIdentity( local.rotation );
		boxDef.Set( local, size );

		if ( desc.friction )
			boxDef.SetFriction( desc.friction[ m ] );

		if ( desc.restitution )
			boxDef.SetRestitution( desc.restitution[ m ] );

		// Mesh proxies never own mass: density 0 keeps a caller that inspects the
		// body's mass data from seeing a map-sized solid.
		boxDef.SetDensity( r32( 0.0 ) );

		const rpcBox* added = body->AddBox( boxDef );

		if ( !added )
			continue;

		rpcBox* box = const_cast<rpcBox*>( added );
		box->meshMaterial = m;
		box->mesh = &entry->mesh;
		box->userData = desc.userData ? desc.userData[ m ] : NULL;
		entry->proxies[ (size_t)m ] = box;
	}

	m_meshes.push_back( entry );
}

//--------------------------------------------------------------------------------------------------
void rpcScene::ClearTriMeshes( )
{
	for ( size_t i = 0; i < m_meshes.size( ); ++i )
		delete m_meshes[ i ];

	m_meshes.clear( );
}

//--------------------------------------------------------------------------------------------------
i32 rpcScene::TriMeshTriangles( ) const
{
	i32 total = 0;
	for ( size_t i = 0; i < m_meshes.size( ); ++i )
		total += m_meshes[ i ]->mesh.TriangleCount( );
	return total;
}

//--------------------------------------------------------------------------------------------------
i32 rpcScene::TriMeshNodes( ) const
{
	i32 total = 0;
	for ( size_t i = 0; i < m_meshes.size( ); ++i )
		total += m_meshes[ i ]->mesh.NodeCount( );
	return total;
}

//--------------------------------------------------------------------------------------------------
void rpcScene::Dump( FILE* file ) const
{
	fprintf( file, "// Ensure 64/32-bit memory compatability with the dump contents\n" );
	fprintf( file, "assert( sizeof( int* ) == %zu );\n", sizeof( int* ) );
	fprintf( file, "scene.SetGravity( rpcVec3( %.15lf, %.15lf, %.15lf ) );\n", m_gravity.x, m_gravity.y, m_gravity.z );
	fprintf( file, "scene.SetAllowSleep( %s );\n", m_allowSleep ? "true" : "false" );
	fprintf( file, "scene.SetEnableFriction( %s );\n", m_enableFriction ? "true" : "false" );

	fprintf( file, "rpcBody** bodies = (rpcBody**)rpcAlloc( sizeof( rpcBody* ) * %d );\n", m_bodyCount );

	i32 i = 0;
	for ( rpcBody* body = m_bodyList; body; body = body->m_next, ++i )
	{
		body->Dump( file, i );
	}

	fprintf( file, "rpcFree( bodies );\n" );
}
