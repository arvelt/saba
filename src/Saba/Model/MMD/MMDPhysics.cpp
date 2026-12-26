//
// Copyright(c) 2016-2017 benikabocha.
// Distributed under the MIT License (http://opensource.org/licenses/MIT)
//

#include "MMDPhysics.h"

#include "MMDNode.h"
#include "MMDModel.h"
#include "Saba/Base/Log.h"

#include <glm/gtc/matrix_transform.hpp>

#include <btBulletCollisionCommon.h>
#include <btBulletDynamicsCommon.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace saba
{
	// 測定用（measure/physics-slice2 のみ。マージしない）
	static const char* MeasureEnv(const char* name)
	{
#pragma warning(suppress : 4996)
		return std::getenv(name);
	}

	float ConvertMMDDamping(float damping)
	{
		const char* mode = MeasureEnv("PUCU_MEASURE_DAMPING");
		if (mode && mode[0] == 'r') { return std::min(std::max(damping, 0.0f), 1.0f); }
		return 1.0f - std::exp(-damping);
	}

	class MMDMotionState : public btMotionState
	{
	public:
		virtual void Reset() = 0;
		virtual void ReflectGlobalTransform() = 0;

		// 配置（PucuPucuDance の変更。P3-2a）: モデルの座標 → 共有ワールドの座標の変換
		void SetFrame(const glm::mat4& frame)
		{
			m_frame = frame;
			m_invFrame = glm::inverse(frame);
		}
		// 動く剛体の姿勢を、配置の差分（Bullet の座標）だけ動かす
		virtual void ShiftTransform(const btTransform& delta) { (void)delta; }

	protected:
		glm::mat4	m_frame = glm::mat4(1);
		glm::mat4	m_invFrame = glm::mat4(1);
	};

	namespace
	{
		glm::mat4 InvZ(const glm::mat4& m)
		{
			const glm::mat4 invZ = glm::scale(glm::mat4(1), glm::vec3(1, 1, -1));
			return invZ * m * invZ;
		}

		// PMX/PMD の回転 (x=pitch, y=yaw, z=roll) を剛体と同じ YXZ 合成 (Ry * Rx * Rz) で行列にする。
		// ジョイントにも剛体と同じ順序を使う (Issue #49)。
		btMatrix3x3 EulerYXZ(const glm::vec3& r)
		{
			const glm::mat4 rx = glm::rotate(glm::mat4(1), r.x, glm::vec3(1, 0, 0));
			const glm::mat4 ry = glm::rotate(glm::mat4(1), r.y, glm::vec3(0, 1, 0));
			const glm::mat4 rz = glm::rotate(glm::mat4(1), r.z, glm::vec3(0, 0, 1));
			const glm::mat4 m = ry * rx * rz;
			return btMatrix3x3(
				m[0][0], m[1][0], m[2][0],
				m[0][1], m[1][1], m[2][1],
				m[0][2], m[1][2], m[2][2]);
		}
	}

	struct MMDFilterCallback : public btOverlapFilterCallback
	{
		bool needBroadphaseCollision(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1) const override
		{
			auto findIt = std::find_if(
				m_nonFilterProxy.begin(),
				m_nonFilterProxy.end(),
				[proxy0, proxy1](const auto& x) {return x == proxy0 || x == proxy1; }
			);
			if (findIt != m_nonFilterProxy.end())
			{
				return true;
			}
			if (m_blockCrossOwner)
			{
				const auto* obj0 = static_cast<const btCollisionObject*>(proxy0->m_clientObject);
				const auto* obj1 = static_cast<const btCollisionObject*>(proxy1->m_clientObject);
				if (obj0 && obj1)
				{
					const int owner0 = obj0->getUserIndex();
					const int owner1 = obj1->getUserIndex();
					if (owner0 > 0 && owner1 > 0 && owner0 != owner1)
					{
						return false;
					}
				}
			}
			bool collides = (proxy0->m_collisionFilterGroup & proxy1->m_collisionFilterMask) != 0;
			collides = collides && (proxy1->m_collisionFilterGroup & proxy0->m_collisionFilterMask);
			return collides;
		}

		std::vector<btBroadphaseProxy*> m_nonFilterProxy;
		bool m_blockCrossOwner = false;
	};

	MMDPhysics::MMDPhysics()
		: m_fps(120.0f)
		, m_maxSubStepCount(10)
	{
	}

	MMDPhysics::~MMDPhysics()
	{
		Destroy();
	}

	bool MMDPhysics::Create()
	{
		m_broadphase = std::make_unique<btDbvtBroadphase>();
		m_collisionConfig = std::make_unique<btDefaultCollisionConfiguration>();
		m_dispatcher = std::make_unique<btCollisionDispatcher>(m_collisionConfig.get());

		m_solver = std::make_unique<btSequentialImpulseConstraintSolver>();

		m_world = std::make_unique<btDiscreteDynamicsWorld>(
			m_dispatcher.get(),
			m_broadphase.get(),
			m_solver.get(),
			m_collisionConfig.get()
			);
		// 手動サブステップ（Issue #336）では 1 回の stepSimulation が常に固定刻み 1 つなので、Bullet の
		// 遅延モーションステート補間（m_localTime - fixedTimeStep）を有効にすると描画用の姿勢が常に 1 刻み余分に遅れる。
		// 遅延補間を切って、最後のサブステップの姿勢をそのままモーションステートへ渡す
		m_world->setLatencyMotionStateInterpolation(false);

		m_world->setGravity(btVector3(0, -9.8f * 10.0f, 0));

		m_groundShape = std::make_unique<btStaticPlaneShape>(btVector3(0, 1, 0), 0.0f);

		btTransform groundTransform;
		groundTransform.setIdentity();

		m_groundMS = std::make_unique<btDefaultMotionState>(groundTransform);

		btRigidBody::btRigidBodyConstructionInfo groundInfo(0, m_groundMS.get(), m_groundShape.get(), btVector3(0, 0, 0));
		m_groundRB = std::make_unique<btRigidBody>(groundInfo);

		m_world->addRigidBody(m_groundRB.get());

		auto filterCB = std::make_unique<MMDFilterCallback>();
		filterCB->m_nonFilterProxy.push_back(m_groundRB->getBroadphaseProxy());
		m_world->getPairCache()->setOverlapFilterCallback(filterCB.get());
		m_filterCB = std::move(filterCB);

		return true;
	}

	void MMDPhysics::Destroy()
	{
		if (m_world != nullptr && m_groundRB != nullptr)
		{
			m_world->removeRigidBody(m_groundRB.get());
		}
		m_rigidBodies.clear();
		m_localTime = 0.0;

		m_broadphase = nullptr;
		m_collisionConfig = nullptr;
		m_dispatcher = nullptr;
		m_solver = nullptr;
		m_world = nullptr;
		m_groundShape = nullptr;
		m_groundMS = nullptr;
		m_groundRB = nullptr;
	}

	void MMDPhysics::SetFPS(float fps)
	{
		m_fps = fps;
	}

	float MMDPhysics::GetFPS() const
	{
		return static_cast<float>(m_fps);
	}

	void MMDPhysics::SetMaxSubStepCount(int numSteps)
	{
		m_maxSubStepCount = numSteps;
	}

	int MMDPhysics::GetMaxSubStepCount() const
	{
		return m_maxSubStepCount;
	}


	// PucuPucuDance の変更（Issue #336）: 手動サブステップ。
	// Bullet の stepSimulation に任せると、キネマティック剛体は最初のサブステップで今フレームの終端姿勢へ一気に跳び、
	// 残りのサブステップではその場に止まる。体が一瞬だけ異常に速く動いて止まる形になるので、
	// ここで固定刻みごとに分け、キネマティック剛体の姿勢をサブステップごとに前フレームの終点→今フレームの終点で補間して渡す。
	// 各サブステップのあと、速度の上限を超えた動く剛体だけを骨の今の姿勢へ戻す（安全弁）
	void MMDPhysics::Update(float time)
	{
		if (m_world == nullptr)
		{
			return;
		}
		const btScalar fixed = static_cast<btScalar>(1.0 / m_fps);
		if (!(fixed > btScalar(0.0)) || !(time > 0.0f))
		{
			return;
		}
		m_localTime += (double)time;
		int numSteps = static_cast<int>(m_localTime / (double)fixed);
		if (numSteps <= 0)
		{
			return;
		}
		// Bullet と同じく、余り時間を引いてから最大サブステップ数で頭打ちにする（上限を超えた分は捨てる）
		m_localTime -= (double)numSteps * (double)fixed;
		if (m_localTime < 0.0) { m_localTime = 0.0; }
		const int steps = std::min(numSteps, m_maxSubStepCount);
		if (steps <= 0)
		{
			return;
		}

		for (MMDRigidBody* rb : m_rigidBodies)
		{
			if (rb != nullptr && rb->IsKinematicFollower()) { rb->BeginKinematicInterpolation(); }
		}
		for (int i = 1; i <= steps; i++)
		{
			const float t = (float)i / (float)steps;
			for (MMDRigidBody* rb : m_rigidBodies)
			{
				if (rb != nullptr && rb->IsKinematicFollower()) { rb->ApplyKinematicInterpolation(t); }
			}
			// 1 回の呼び出しでちょうど 1 サブステップだけ進める（Bullet 側の余り時間は常に 0 になる）
			m_world->stepSimulation(fixed, 1, fixed);
			for (MMDRigidBody* rb : m_rigidBodies)
			{
				if (rb != nullptr && rb->RecoverIfOverLimit(this, m_maxLinearSpeed, m_maxAngularSpeed))
				{
					m_recoveryCount++;
				}
			}
		}
		for (MMDRigidBody* rb : m_rigidBodies)
		{
			if (rb != nullptr && rb->IsKinematicFollower()) { rb->EndKinematicInterpolation(); }
		}
	}

	void MMDPhysics::SetVelocityLimits(float linearMax, float angularMax)
	{
		if (linearMax > 0.0f) { m_maxLinearSpeed = linearMax; }
		if (angularMax > 0.0f) { m_maxAngularSpeed = angularMax; }
	}

	void MMDPhysics::AddRigidBody(MMDRigidBody * mmdRB)
	{
		m_world->addRigidBody(
			mmdRB->GetRigidBody(),
			1 << mmdRB->GetGroup(),
			mmdRB->GetGroupMask()
		);
		// Bullet の addRigidBody は剛体の重力をワールドの既定値で上書きする（PucuPucuDance の変更。Issue #336）。
		// 物理の強さで剛体ごとに掛けた倍率を入れ直す（入れ直しのたびに保つ）
		if (mmdRB != nullptr && mmdRB->GetRigidBody() != nullptr)
		{
			const btVector3 gravity = m_world->getGravity() * mmdRB->GravityScale();
			mmdRB->ApplyGravity(gravity.x(), gravity.y(), gravity.z());
		}
		if (std::find(m_rigidBodies.begin(), m_rigidBodies.end(), mmdRB) == m_rigidBodies.end())
		{
			m_rigidBodies.push_back(mmdRB);
		}
	}

	void MMDPhysics::RemoveRigidBody(MMDRigidBody * mmdRB)
	{
		m_world->removeRigidBody(mmdRB->GetRigidBody());
		m_rigidBodies.erase(std::remove(m_rigidBodies.begin(), m_rigidBodies.end(), mmdRB), m_rigidBodies.end());
	}

	void MMDPhysics::AddJoint(MMDJoint * mmdJoint)
	{
		if (mmdJoint->GetConstraint() != nullptr)
		{
			m_world->addConstraint(mmdJoint->GetConstraint());
		}
	}

	void MMDPhysics::RemoveJoint(MMDJoint * mmdJoint)
	{
		if (mmdJoint->GetConstraint() != nullptr)
		{
			m_world->removeConstraint(mmdJoint->GetConstraint());
		}
	}

	btDiscreteDynamicsWorld * MMDPhysics::GetDynamicsWorld() const
	{
		return m_world.get();
	}

	void MMDPhysics::SetBlockCrossOwner(bool block)
	{
		if (m_filterCB)
		{
			static_cast<MMDFilterCallback*>(m_filterCB.get())->m_blockCrossOwner = block;
		}
	}

	bool MMDPhysics::BlockCrossOwner() const
	{
		return m_filterCB && static_cast<MMDFilterCallback*>(m_filterCB.get())->m_blockCrossOwner;
	}

	//*******************
	// MMDRigidBody
	//*******************

	class DefaultMotionState : public MMDMotionState
	{
	public:
		DefaultMotionState(const glm::mat4& transform)
		{
			glm::mat4 trans = InvZ(transform);
			m_transform.setFromOpenGLMatrix(&trans[0][0]);
			m_initialTransform = m_transform;
		}

		void getWorldTransform(btTransform& worldTransform) const override
		{
			worldTransform = m_transform;
		}

		void setWorldTransform(const btTransform& worldTransform) override
		{
			m_transform = worldTransform;
		}

		virtual void Reset() override
		{
			m_transform = m_initialTransform;
		}

		virtual void ReflectGlobalTransform() override
		{
		}

		void ShiftTransform(const btTransform& delta) override
		{
			m_transform = delta * m_transform;
			m_initialTransform = delta * m_initialTransform;
		}

	private:
		btTransform	m_initialTransform;
		btTransform	m_transform;
	};

	class DynamicMotionState : public MMDMotionState
	{
	public:
		DynamicMotionState(MMDNode* node, const glm::mat4& offset, bool override = true)
			: m_node(node)
			, m_offset(offset)
			, m_override(override)
		{
			m_invOffset = glm::inverse(offset);
			Reset();
		}

		void getWorldTransform(btTransform& worldTransform) const override
		{
			worldTransform = m_transform;
		}

		void setWorldTransform(const btTransform& worldTransform) override
		{
			m_transform = worldTransform;
		}

		void Reset() override
		{
			glm::mat4 global = InvZ(m_frame * m_node->GetGlobalTransform() * m_offset);
			m_transform.setFromOpenGLMatrix(&global[0][0]);
		}

		void ShiftTransform(const btTransform& delta) override
		{
			m_transform = delta * m_transform;
		}

		void ReflectGlobalTransform() override
		{
			alignas(16) glm::mat4 world;
			m_transform.getOpenGLMatrix(&world[0][0]);
			glm::mat4 btGlobal = m_invFrame * InvZ(world) * m_invOffset;

			if (m_override)
			{
				m_node->SetGlobalTransform(btGlobal);
				m_node->UpdateChildTransform();
			}
		}

	private:
		MMDNode*	m_node;
		glm::mat4	m_offset;
		glm::mat4	m_invOffset;
		btTransform	m_transform;
		bool		m_override;
	};

	class DynamicAndBoneMergeMotionState : public MMDMotionState
	{
	public:
		DynamicAndBoneMergeMotionState(MMDNode* node, const glm::mat4& offset, bool override = true)
			: m_node(node)
			, m_offset(offset)
			, m_override(override)
		{
			m_invOffset = glm::inverse(offset);
			Reset();
		}

		void getWorldTransform(btTransform& worldTransform) const override
		{
			worldTransform = m_transform;
		}

		void setWorldTransform(const btTransform& worldTransform) override
		{
			m_transform = worldTransform;
		}

		void Reset() override
		{
			glm::mat4 global = InvZ(m_frame * m_node->GetGlobalTransform() * m_offset);
			m_transform.setFromOpenGLMatrix(&global[0][0]);
		}

		void ShiftTransform(const btTransform& delta) override
		{
			m_transform = delta * m_transform;
		}

		void ReflectGlobalTransform() override
		{
			alignas(16) glm::mat4 world;
			m_transform.getOpenGLMatrix(&world[0][0]);
			glm::mat4 btGlobal = m_invFrame * InvZ(world) * m_invOffset;
			glm::mat4 global = m_node->GetGlobalTransform();
			btGlobal[3] = global[3];

			if (m_override)
			{
				m_node->SetGlobalTransform(btGlobal);
				m_node->UpdateChildTransform();
			}
		}

	private:
		MMDNode*	m_node;
		glm::mat4	m_offset;
		glm::mat4	m_invOffset;
		btTransform	m_transform;
		bool		m_override;

	};

	class KinematicMotionState : public MMDMotionState
	{
	public:
		KinematicMotionState(MMDNode* node, const glm::mat4& offset)
			: m_node(node)
			, m_offset(offset)
		{
		}

		void getWorldTransform(btTransform& worldTransform) const override
		{
			if (m_hasOverride)
			{
				worldTransform = m_override;
				return;
			}
			worldTransform = LiveTransform();
		}

		void setWorldTransform(const btTransform& worldTransform) override
		{
		}

		void Reset() override
		{
			// 姿勢合わせ・リセットで骨の姿勢が跳んだときは、前の補間状態を引き継がない
			m_hasLast = false;
			m_hasInterpTarget = false;
			m_hasOverride = false;
		}

		void ReflectGlobalTransform() override
		{
		}

		// 配置の差分だけ動かす（PucuPucuDance の変更。Issue #336）。
		// 前フレームの終点と補間中の姿勢も同じ差分だけ動かし、配置変更の瞬間に旧位置から滑らないようにする
		void ShiftTransform(const btTransform& delta) override
		{
			if (m_hasLast) { m_last = delta * m_last; }
			if (m_hasInterpTarget)
			{
				m_interpStart = delta * m_interpStart;
				m_interpTarget = delta * m_interpTarget;
			}
			if (m_hasOverride) { m_override = delta * m_override; }
		}

		// このフレームの終点（骨の今の姿勢）を取り込む
		void BeginInterpolation()
		{
			m_interpTarget = LiveTransform();
			if (!m_hasLast)
			{
				m_last = m_interpTarget;
				m_hasLast = true;
			}
			m_interpStart = m_last;
			m_hasInterpTarget = true;
		}

		// 前フレームの終点 → 今フレームの終点を t (0..1) で補間した姿勢を返す
		void ApplyInterpolation(float t)
		{
			if (!m_hasInterpTarget)
			{
				return;
			}
			if (t >= 1.0f)
			{
				m_override = m_interpTarget;
			}
			else
			{
				btVector3 origin = m_interpStart.getOrigin().lerp(m_interpTarget.getOrigin(), t);
				btQuaternion qa = m_interpStart.getRotation();
				btQuaternion qb = m_interpTarget.getRotation();
				if (qa.dot(qb) < btScalar(0.0)) { qb = -qb; }
				btQuaternion q = qa.slerp(qb, t);
				q.normalize();
				m_override.setOrigin(origin);
				m_override.setRotation(q);
			}
			m_hasOverride = true;
		}

		// 補間を終え、そのフレームの終点姿勢を読む状態に戻す
		void EndInterpolation()
		{
			if (m_hasInterpTarget)
			{
				m_last = m_interpTarget;
				m_hasLast = true;
			}
			m_hasOverride = false;
			m_hasInterpTarget = false;
		}

	private:
		btTransform LiveTransform() const
		{
			glm::mat4 m;
			if (m_node != nullptr)
			{
				m = m_frame * m_node->GetGlobalTransform() * m_offset;
			}
			else
			{
				m = m_frame * m_offset;
			}
			m = InvZ(m);
			btTransform transform;
			transform.setFromOpenGLMatrix(&m[0][0]);
			return transform;
		}

		MMDNode*	m_node;
		glm::mat4	m_offset;
		btTransform	m_last;
		btTransform	m_interpStart;
		btTransform	m_interpTarget;
		btTransform	m_override;
		bool		m_hasLast = false;
		bool		m_hasInterpTarget = false;
		bool		m_hasOverride = false;
	};

	MMDRigidBody::MMDRigidBody()
		: m_rigidBodyType(RigidBodyType::Kinematic)
		, m_group(0)
		, m_groupMask(0)
		, m_node(0)
		, m_offsetMat(1)
	{
	}

	MMDRigidBody::~MMDRigidBody()
	{
	}

	bool MMDRigidBody::Create(const PMDRigidBodyExt& pmdRigidBody, MMDModel* model, MMDNode* node)
	{
		Destroy();

		switch (pmdRigidBody.m_shapeType)
		{
		case PMDRigidBodyShape::Sphere:
			m_shape = std::make_unique<btSphereShape>(pmdRigidBody.m_shapeWidth);
			break;
		case PMDRigidBodyShape::Box:
			m_shape = std::make_unique<btBoxShape>(btVector3(
				pmdRigidBody.m_shapeWidth,
				pmdRigidBody.m_shapeHeight,
				pmdRigidBody.m_shapeDepth
			));
			break;
		case PMDRigidBodyShape::Capsule:
			m_shape = std::make_unique<btCapsuleShape>(
				pmdRigidBody.m_shapeWidth,
				pmdRigidBody.m_shapeHeight
				);
			break;
		default:
			break;
		}
		if (m_shape == nullptr)
		{
			return false;
		}

		btScalar mass(0.0f);
		btVector3 localInteria(0, 0, 0);
		if (pmdRigidBody.m_rigidBodyType != PMDRigidBodyOperation::Static)
		{
			mass = pmdRigidBody.m_rigidBodyWeight;
		}
		if (mass != 0)
		{
			m_shape->calculateLocalInertia(mass, localInteria);
		}

		auto rx = glm::rotate(glm::mat4(1), pmdRigidBody.m_rot.x, glm::vec3(1, 0, 0));
		auto ry = glm::rotate(glm::mat4(1), pmdRigidBody.m_rot.y, glm::vec3(0, 1, 0));
		auto rz = glm::rotate(glm::mat4(1), pmdRigidBody.m_rot.z, glm::vec3(0, 0, 1));
		glm::mat4 rotMat = ry * rx * rz;
		glm::mat4 translateMat = glm::translate(glm::mat4(1), pmdRigidBody.m_pos);

		glm::mat4 rbMat = translateMat * rotMat;
		if (node != nullptr)
		{
			glm::mat4 global = node->GetGlobalTransform();
			rbMat = InvZ(global) * rbMat;
		}
		else
		{
			MMDNode* root = model->GetNodeManager()->GetMMDNode(0);
			glm::mat4 global = root->GetGlobalTransform();
			rbMat = InvZ(global) * rbMat;
		}
		rbMat = InvZ(rbMat);

		if (node != nullptr)
		{
			m_offsetMat = glm::inverse(node->GetGlobalTransform()) * rbMat;
		}
		else
		{
			MMDNode* root = model->GetNodeManager()->GetMMDNode(0);
			m_offsetMat = glm::inverse(root->GetGlobalTransform()) * rbMat;
		}

		btMotionState* motionState = nullptr;
		MMDNode* kinematicNode = nullptr;
		bool overrideNode = true;
		if (node != nullptr)
		{
			kinematicNode = node;
		}
		else
		{
			kinematicNode = model->GetNodeManager()->GetMMDNode(0);
			overrideNode = false;
		}
		if (pmdRigidBody.m_rigidBodyType == PMDRigidBodyOperation::Static)
		{
			m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
			motionState = m_kinematicMotionState.get();
		}
		else if (pmdRigidBody.m_rigidBodyType == PMDRigidBodyOperation::Dynamic)
		{
			m_activeMotionState = std::make_unique<DynamicMotionState>(kinematicNode, m_offsetMat, overrideNode);
			m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
			motionState = m_activeMotionState.get();
		}
		else if (pmdRigidBody.m_rigidBodyType == PMDRigidBodyOperation::DynamicAdjustBone)
		{
			m_activeMotionState = std::make_unique<DynamicAndBoneMergeMotionState>(kinematicNode, m_offsetMat, overrideNode);
			m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
			motionState = m_activeMotionState.get();
		}

		btRigidBody::btRigidBodyConstructionInfo rbInfo(mass, motionState, m_shape.get(), localInteria);
		rbInfo.m_linearDamping = pmdRigidBody.m_rigidBodyPosDimmer;
		rbInfo.m_angularDamping = pmdRigidBody.m_rigidBodyRotDimmer;
		rbInfo.m_restitution = pmdRigidBody.m_rigidBodyRecoil;
		rbInfo.m_friction = pmdRigidBody.m_rigidBodyFriction;
		rbInfo.m_additionalDamping = true;

		m_baseLinearDamping = rbInfo.m_linearDamping;
		m_baseAngularDamping = rbInfo.m_angularDamping;
		m_gravityScale = 1.0f;
		m_rigidBody = std::make_unique<btRigidBody>(rbInfo);
		m_rigidBody->setUserPointer(this);
		m_rigidBody->setSleepingThresholds(0.01f, glm::radians(0.1f));
		m_rigidBody->setActivationState(DISABLE_DEACTIVATION);
		if (pmdRigidBody.m_rigidBodyType == PMDRigidBodyOperation::Static)
		{
			m_rigidBody->setCollisionFlags(m_rigidBody->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
		}

		m_rigidBodyType = (RigidBodyType)pmdRigidBody.m_rigidBodyType;
		m_group = pmdRigidBody.m_groupIndex;
		m_groupMask = pmdRigidBody.m_groupTarget;
		m_node = node;
		m_name = pmdRigidBody.m_rigidBodyName.ToUtf8String();

		return true;
	}

	bool MMDRigidBody::Create(const PMXRigidbody & pmxRigidBody, MMDModel* model, MMDNode * node)
	{
		Destroy();

		switch (pmxRigidBody.m_shape)
		{
		case PMXRigidbody::Shape::Sphere:
			m_shape = std::make_unique<btSphereShape>(pmxRigidBody.m_shapeSize.x);
			break;
		case PMXRigidbody::Shape::Box:
			m_shape = std::make_unique<btBoxShape>(btVector3(
				pmxRigidBody.m_shapeSize.x,
				pmxRigidBody.m_shapeSize.y,
				pmxRigidBody.m_shapeSize.z
			));
			break;
		case PMXRigidbody::Shape::Capsule:
			m_shape = std::make_unique<btCapsuleShape>(
				pmxRigidBody.m_shapeSize.x,
				pmxRigidBody.m_shapeSize.y
				);
			break;
		default:
			break;
		}
		if (m_shape == nullptr)
		{
			return false;
		}

		btScalar mass(0.0f);
		btVector3 localInteria(0, 0, 0);
		if (pmxRigidBody.m_op != PMXRigidbody::Operation::Static)
		{
			mass = pmxRigidBody.m_mass;
			if (const char* v = MeasureEnv("PUCU_MEASURE_MASS_MIN")) { mass = std::max(mass, btScalar(std::atof(v))); }
		}
		if (mass != 0)
		{
			m_shape->calculateLocalInertia(mass, localInteria);
		}

		auto rx = glm::rotate(glm::mat4(1), pmxRigidBody.m_rotate.x, glm::vec3(1, 0, 0));
		auto ry = glm::rotate(glm::mat4(1), pmxRigidBody.m_rotate.y, glm::vec3(0, 1, 0));
		auto rz = glm::rotate(glm::mat4(1), pmxRigidBody.m_rotate.z, glm::vec3(0, 0, 1));
		glm::mat4 rotMat = ry * rx * rz;
		glm::mat4 translateMat = glm::translate(glm::mat4(1), pmxRigidBody.m_translate);

		glm::mat4 rbMat = InvZ(translateMat * rotMat);

		MMDNode* kinematicNode = nullptr;
		if (node != nullptr)
		{
			m_offsetMat = glm::inverse(node->GetGlobalTransform()) * rbMat;
			kinematicNode = node;
		}
		else
		{
			MMDNode* root = model->GetNodeManager()->GetMMDNode(0);
			m_offsetMat = glm::inverse(root->GetGlobalTransform()) * rbMat;
			kinematicNode = root;
		}

		btMotionState* MMDMotionState = nullptr;
		if (pmxRigidBody.m_op == PMXRigidbody::Operation::Static)
		{
			m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
			MMDMotionState = m_kinematicMotionState.get();
		}
		else
		{
			if (node != nullptr)
			{
				if (pmxRigidBody.m_op == PMXRigidbody::Operation::Dynamic)
				{
					m_activeMotionState = std::make_unique<DynamicMotionState>(kinematicNode, m_offsetMat);
					m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
					MMDMotionState = m_activeMotionState.get();
				}
				else if (pmxRigidBody.m_op == PMXRigidbody::Operation::DynamicAndBoneMerge)
				{
					m_activeMotionState = std::make_unique<DynamicAndBoneMergeMotionState>(kinematicNode, m_offsetMat);
					m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
					MMDMotionState = m_activeMotionState.get();
				}
			}
			else
			{
				m_activeMotionState = std::make_unique<DefaultMotionState>(m_offsetMat);
				m_kinematicMotionState = std::make_unique<KinematicMotionState>(kinematicNode, m_offsetMat);
				MMDMotionState = m_activeMotionState.get();
			}
		}

		btRigidBody::btRigidBodyConstructionInfo rbInfo(mass, MMDMotionState, m_shape.get(), localInteria);
		rbInfo.m_linearDamping = ConvertMMDDamping(pmxRigidBody.m_translateDimmer);
		rbInfo.m_angularDamping = ConvertMMDDamping(pmxRigidBody.m_rotateDimmer);
		rbInfo.m_restitution = pmxRigidBody.m_repulsion;
		rbInfo.m_friction = pmxRigidBody.m_friction;
		rbInfo.m_additionalDamping = true;

		m_baseLinearDamping = rbInfo.m_linearDamping;
		m_baseAngularDamping = rbInfo.m_angularDamping;
		m_gravityScale = 1.0f;
		m_rigidBody = std::make_unique<btRigidBody>(rbInfo);
		m_rigidBody->setUserPointer(this);
		m_rigidBody->setSleepingThresholds(0.01f, glm::radians(0.1f));
		m_rigidBody->setActivationState(DISABLE_DEACTIVATION);
		if (pmxRigidBody.m_op == PMXRigidbody::Operation::Static)
		{
			m_rigidBody->setCollisionFlags(m_rigidBody->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
		}

		m_rigidBodyType = (RigidBodyType)pmxRigidBody.m_op;
		m_group = pmxRigidBody.m_group;
		m_groupMask = pmxRigidBody.m_collisionGroup;
		m_node = node;
		m_name = pmxRigidBody.m_name;

		return true;
	}

	void MMDRigidBody::Destroy()
	{
		m_shape = nullptr;
	}

	btRigidBody * MMDRigidBody::GetRigidBody() const
	{
		return m_rigidBody.get();
	}

	uint16_t MMDRigidBody::GetGroup() const
	{
		return m_group;
	}

	uint16_t MMDRigidBody::GetGroupMask() const
	{
		return m_groupMask;
	}

	void MMDRigidBody::SetActivation(bool activation)
	{
		// btRigidBody::setMotionState はモーションステートの変換で剛体の worldTransform を上書きする。
		// 状態が変わっていない呼び出し（毎フレームの SetActivation(true) など）で呼ぶと、物理の姿勢が
		// 前フレームの描画用補間姿勢に戻り、エネルギーが注入される。状態が変わる時だけ呼ぶ
		if (m_rigidBodyType == RigidBodyType::Kinematic)
		{
			return;
		}
		const int flags = m_rigidBody->getCollisionFlags();
		const bool kinematic = (flags & btCollisionObject::CF_KINEMATIC_OBJECT) != 0;
		if (activation)
		{
			if (!kinematic) { return; }
			m_rigidBody->setCollisionFlags(flags & ~btCollisionObject::CF_KINEMATIC_OBJECT);
			m_rigidBody->setMotionState(m_activeMotionState.get());
			m_rigidBody->updateInertiaTensor();	// setMotionState は worldTransform だけを差し替えるので、慣性テンソルを合わせ直す
		}
		else
		{
			if (kinematic) { return; }
			m_rigidBody->setCollisionFlags(flags | btCollisionObject::CF_KINEMATIC_OBJECT);
			m_rigidBody->setMotionState(m_kinematicMotionState.get());
		}
	}

	void MMDRigidBody::ResetTransform()
	{
		if (m_activeMotionState != nullptr)
		{
			m_activeMotionState->Reset();
		}
		if (m_kinematicMotionState != nullptr)
		{
			m_kinematicMotionState->Reset();
		}
	}

	void MMDRigidBody::Reset(MMDPhysics* physics)
	{
		auto cache = physics->GetDynamicsWorld()->getPairCache();
		if (cache != nullptr)
		{
			auto dispatcher = physics->GetDynamicsWorld()->getDispatcher();
			cache->cleanProxyFromPairs(m_rigidBody->getBroadphaseHandle(), dispatcher);
		}
		m_rigidBody->setAngularVelocity(btVector3(0, 0, 0));
		m_rigidBody->setLinearVelocity(btVector3(0, 0, 0));
		m_rigidBody->clearForces();
	}

	void MMDRigidBody::ZeroVelocity()
	{
		if (m_rigidBody == nullptr) { return; }
		m_rigidBody->setLinearVelocity(btVector3(0, 0, 0));
		m_rigidBody->setAngularVelocity(btVector3(0, 0, 0));
		m_rigidBody->setInterpolationLinearVelocity(btVector3(0, 0, 0));
		m_rigidBody->setInterpolationAngularVelocity(btVector3(0, 0, 0));
		m_rigidBody->clearForces();
	}

	void MMDRigidBody::SetDamping(float linear, float angular)
	{
		if (m_rigidBody == nullptr) { return; }
		m_rigidBody->setDamping(btScalar(linear), btScalar(angular));
	}

	void MMDRigidBody::SetGravityScale(float scale)
	{
		m_gravityScale = scale;
	}

	void MMDRigidBody::ApplyGravity(float x, float y, float z)
	{
		if (m_rigidBody == nullptr) { return; }
		m_rigidBody->setGravity(btVector3(btScalar(x), btScalar(y), btScalar(z)));
	}

	void MMDRigidBody::BeginKinematicInterpolation()
	{
		if (m_kinematicMotionState == nullptr) { return; }
		static_cast<KinematicMotionState*>(m_kinematicMotionState.get())->BeginInterpolation();
	}

	void MMDRigidBody::ApplyKinematicInterpolation(float t)
	{
		if (m_kinematicMotionState == nullptr) { return; }
		static_cast<KinematicMotionState*>(m_kinematicMotionState.get())->ApplyInterpolation(t);
	}

	void MMDRigidBody::EndKinematicInterpolation()
	{
		if (m_kinematicMotionState == nullptr) { return; }
		static_cast<KinematicMotionState*>(m_kinematicMotionState.get())->EndInterpolation();
	}

	bool MMDRigidBody::RecoverIfOverLimit(MMDPhysics* physics, float maxLinearSpeed, float maxAngularSpeed)
	{
		if (m_rigidBody == nullptr || physics == nullptr) { return false; }
		if (m_rigidBody->isStaticOrKinematicObject()) { return false; }
		const btVector3 v = m_rigidBody->getLinearVelocity();
		const btVector3 w = m_rigidBody->getAngularVelocity();
		const bool finite = std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z())
			&& std::isfinite(w.x()) && std::isfinite(w.y()) && std::isfinite(w.z());
		const btScalar maxLinear2 = btScalar(maxLinearSpeed) * btScalar(maxLinearSpeed);
		const btScalar maxAngular2 = btScalar(maxAngularSpeed) * btScalar(maxAngularSpeed);
		const bool over = !finite
			|| (maxLinearSpeed > 0.0f && v.length2() > maxLinear2)
			|| (maxAngularSpeed > 0.0f && w.length2() > maxAngular2);
		if (!over)
		{
			return false;
		}
		// その剛体だけを、骨の今の姿勢（初期姿勢）へ戻して速度・力を消す
		if (m_activeMotionState != nullptr)
		{
			m_activeMotionState->Reset();
			btTransform t;
			m_activeMotionState->getWorldTransform(t);
			m_rigidBody->setCenterOfMassTransform(t);
			m_rigidBody->setInterpolationWorldTransform(t);
		}
		Reset(physics);
		return true;
	}

	void MMDRigidBody::SetWorldFrame(const glm::mat4& frame)
	{
		if (frame == m_frame) { return; }	// 変わらないなら何もしない（速度も消さない）
		const glm::mat4 delta = frame * glm::inverse(m_frame);
		m_frame = frame;
		if (m_activeMotionState != nullptr) { m_activeMotionState->SetFrame(frame); }
		if (m_kinematicMotionState != nullptr) { m_kinematicMotionState->SetFrame(frame); }
		if (m_rigidBody == nullptr) { return; }

		// 剛体を差分だけ動かし、速度を 0 にする（飛ばさない）
		alignas(16) glm::mat4 dz = InvZ(delta);
		btTransform d;
		d.setFromOpenGLMatrix(&dz[0][0]);
		const btTransform t = d * m_rigidBody->getWorldTransform();
		// setWorldTransform は慣性テンソルを更新しない。回転を含む配置でも物理が同じになるよう setCenterOfMassTransform を使う
		m_rigidBody->setCenterOfMassTransform(t);
		m_rigidBody->setInterpolationWorldTransform(t);
		m_rigidBody->setLinearVelocity(btVector3(0, 0, 0));
		m_rigidBody->setAngularVelocity(btVector3(0, 0, 0));
		m_rigidBody->setInterpolationLinearVelocity(btVector3(0, 0, 0));
		m_rigidBody->setInterpolationAngularVelocity(btVector3(0, 0, 0));
		m_rigidBody->clearForces();
		if (m_activeMotionState != nullptr) { m_activeMotionState->ShiftTransform(d); }
		if (m_kinematicMotionState != nullptr) { m_kinematicMotionState->ShiftTransform(d); }
	}

	void MMDRigidBody::ReflectGlobalTransform()
	{
		if (m_activeMotionState != nullptr)
		{
			m_activeMotionState->ReflectGlobalTransform();
		}
		if (m_kinematicMotionState != nullptr)
		{
			m_kinematicMotionState->ReflectGlobalTransform();
		}
	}

	void MMDRigidBody::CalcLocalTransform()
	{
		if (m_node != nullptr)
		{
			auto parent = m_node->GetParent();
			if (parent != nullptr)
			{
				auto local = glm::inverse(parent->GetGlobalTransform()) * m_node->GetGlobalTransform();
				m_node->SetLocalTransform(local);
			}
			else
			{
				m_node->SetLocalTransform(m_node->GetGlobalTransform());
			}
		}
	}

	glm::mat4 MMDRigidBody::GetTransform()
	{
		btTransform transform = m_rigidBody->getCenterOfMassTransform();
		alignas(16) glm::mat4 mat;
		transform.getOpenGLMatrix(&mat[0][0]);
		return InvZ(mat);
	}


	//*******************
	// MMDJoint
	//*******************
	MMDJoint::MMDJoint()
	{
	}

	MMDJoint::~MMDJoint()
	{
	}

	bool MMDJoint::CreateJoint(const PMDJointExt& pmdJoint, MMDRigidBody* rigidBodyA, MMDRigidBody* rigidBodyB)
	{
		Destroy();

		btMatrix3x3 rotMat;
		rotMat = EulerYXZ(glm::vec3(pmdJoint.m_jointRot.x, pmdJoint.m_jointRot.y, pmdJoint.m_jointRot.z));

		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(btVector3(
			pmdJoint.m_jointPos.x,
			pmdJoint.m_jointPos.y,
			pmdJoint.m_jointPos.z
		));
		transform.setBasis(rotMat);

		btTransform invA = rigidBodyA->GetRigidBody()->getWorldTransform().inverse();
		btTransform invB = rigidBodyB->GetRigidBody()->getWorldTransform().inverse();
		invA = invA * transform;
		invB = invB * transform;

		auto constraint = std::make_unique<btGeneric6DofSpringConstraint>(
			*rigidBodyA->GetRigidBody(),
			*rigidBodyB->GetRigidBody(),
			invA,
			invB,
			true);
		constraint->setLinearLowerLimit(btVector3(
			pmdJoint.m_constrainPos1.x,
			pmdJoint.m_constrainPos1.y,
			pmdJoint.m_constrainPos1.z
		));
		constraint->setLinearUpperLimit(btVector3(
			pmdJoint.m_constrainPos2.x,
			pmdJoint.m_constrainPos2.y,
			pmdJoint.m_constrainPos2.z
		));

		constraint->setAngularLowerLimit(btVector3(
			pmdJoint.m_constrainRot1.x,
			pmdJoint.m_constrainRot1.y,
			pmdJoint.m_constrainRot1.z
		));
		constraint->setAngularUpperLimit(btVector3(
			pmdJoint.m_constrainRot2.x,
			pmdJoint.m_constrainRot2.y,
			pmdJoint.m_constrainRot2.z
		));

		if (pmdJoint.m_springPos.x != 0)
		{
			constraint->enableSpring(0, true);
			constraint->setStiffness(0, pmdJoint.m_springPos.x);
		}
		if (pmdJoint.m_springPos.y != 0)
		{
			constraint->enableSpring(1, true);
			constraint->setStiffness(1, pmdJoint.m_springPos.y);
		}
		if (pmdJoint.m_springPos.z != 0)
		{
			constraint->enableSpring(2, true);
			constraint->setStiffness(2, -pmdJoint.m_springPos.z);
		}
		if (pmdJoint.m_springRot.x != 0)
		{
			constraint->enableSpring(3, true);
			constraint->setStiffness(3, pmdJoint.m_springRot.x);
		}
		if (pmdJoint.m_springRot.y != 0)
		{
			constraint->enableSpring(4, true);
			constraint->setStiffness(4, pmdJoint.m_springRot.y);
		}
		if (pmdJoint.m_springRot.z != 0)
		{
			constraint->enableSpring(5, true);
			constraint->setStiffness(5, pmdJoint.m_springRot.z);
		}

		m_constraint = std::move(constraint);

		return true;
	}

	bool MMDJoint::CreateJoint(const PMXJoint& pmxJoint, MMDRigidBody* rigidBodyA, MMDRigidBody* rigidBodyB)
	{
		Destroy();

		btMatrix3x3 rotMat;
		rotMat = EulerYXZ(glm::vec3(pmxJoint.m_rotate.x, pmxJoint.m_rotate.y, pmxJoint.m_rotate.z));

		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(btVector3(
			pmxJoint.m_translate.x,
			pmxJoint.m_translate.y,
			pmxJoint.m_translate.z
		));
		transform.setBasis(rotMat);

		btTransform invA = rigidBodyA->GetRigidBody()->getWorldTransform().inverse();
		btTransform invB = rigidBodyB->GetRigidBody()->getWorldTransform().inverse();
		invA = invA * transform;
		invB = invB * transform;

		auto constraint = std::make_unique<btGeneric6DofSpringConstraint>(
			*rigidBodyA->GetRigidBody(),
			*rigidBodyB->GetRigidBody(),
			invA,
			invB,
			true);
		constraint->setLinearLowerLimit(btVector3(
			pmxJoint.m_translateLowerLimit.x,
			pmxJoint.m_translateLowerLimit.y,
			pmxJoint.m_translateLowerLimit.z
		));
		constraint->setLinearUpperLimit(btVector3(
			pmxJoint.m_translateUpperLimit.x,
			pmxJoint.m_translateUpperLimit.y,
			pmxJoint.m_translateUpperLimit.z
		));

		constraint->setAngularLowerLimit(btVector3(
			pmxJoint.m_rotateLowerLimit.x,
			pmxJoint.m_rotateLowerLimit.y,
			pmxJoint.m_rotateLowerLimit.z
		));
		constraint->setAngularUpperLimit(btVector3(
			pmxJoint.m_rotateUpperLimit.x,
			pmxJoint.m_rotateUpperLimit.y,
			pmxJoint.m_rotateUpperLimit.z
		));

		if (pmxJoint.m_springTranslateFactor.x != 0)
		{
			constraint->enableSpring(0, true);
			constraint->setStiffness(0, pmxJoint.m_springTranslateFactor.x);
		}
		if (pmxJoint.m_springTranslateFactor.y != 0)
		{
			constraint->enableSpring(1, true);
			constraint->setStiffness(1, pmxJoint.m_springTranslateFactor.y);
		}
		if (pmxJoint.m_springTranslateFactor.z != 0)
		{
			constraint->enableSpring(2, true);
			constraint->setStiffness(2, pmxJoint.m_springTranslateFactor.z);
		}
		if (pmxJoint.m_springRotateFactor.x != 0)
		{
			constraint->enableSpring(3, true);
			constraint->setStiffness(3, pmxJoint.m_springRotateFactor.x);
		}
		if (pmxJoint.m_springRotateFactor.y != 0)
		{
			constraint->enableSpring(4, true);
			constraint->setStiffness(4, pmxJoint.m_springRotateFactor.y);
		}
		if (pmxJoint.m_springRotateFactor.z != 0)
		{
			constraint->enableSpring(5, true);
			constraint->setStiffness(5, pmxJoint.m_springRotateFactor.z);
		}

		m_constraint = std::move(constraint);

		return true;
	}

	void MMDJoint::Destroy()
	{
		m_constraint = nullptr;
	}

	btTypedConstraint * MMDJoint::GetConstraint() const
	{
		return m_constraint.get();
	}

}
