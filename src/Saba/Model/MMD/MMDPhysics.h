//
// Copyright(c) 2016-2017 benikabocha.
// Distributed under the MIT License (http://opensource.org/licenses/MIT)
//

#ifndef SABA_MODEL_MMDMODEL_MMDPHYSICS_H_
#define SABA_MODEL_MMDMODEL_MMDPHYSICS_H_

#include "PMDFile.h"
#include "PMXFile.h"

#include <glm/vec3.hpp>
#include <glm/mat4x4.hpp>

#include <vector>
#include <memory>
#include <cinttypes>

// Bullet Types
class btRigidBody;
class btCollisionShape;
class btTypedConstraint;
class btDiscreteDynamicsWorld;
class btBroadphaseInterface;
class btDefaultCollisionConfiguration;
class btCollisionDispatcher;
class btSequentialImpulseConstraintSolver;
class btMotionState;
struct btOverlapFilterCallback;

namespace saba
{
	class MMDPhysics;
	class MMDModel;
	class MMDNode;

	// PMX の剛体の移動減衰・回転減衰を、Bullet の減衰の式に合わせて変換する（PucuPucuDance の変更。Issue #133）。
	// MMD の旧式の1秒あたり速度保持率 e^(-d) を、Bullet の新式の保持率 (1 - d') に合わせる: d' = 1 - e^(-d)。
	// PMX の生値に対して読み込み時に1回だけ呼ぶ。変換後の値を再度この関数へ渡さないこと。
	float ConvertMMDDamping(float damping);

	// 動く剛体の質量の下限（PucuPucuDance の変更）。極端に軽い剛体があると髪などが大きく伸びるため、
	// 0 より大きく下限未満の質量は下限に持ち上げる。0 以下は「動かない」などの意味を持つので変えない。
	// ボーン追従（Static）の剛体には呼ばない。
	constexpr float kMMDMinDynamicMass = 0.01f;
	float ApplyMMDMassFloor(float mass);

	class MMDMotionState;

	class MMDRigidBody
	{
	public:
		MMDRigidBody();
		~MMDRigidBody();
		MMDRigidBody(const MMDRigidBody& rhs) = delete;
		MMDRigidBody& operator = (const MMDRigidBody& rhs) = delete;

		bool Create(const PMDRigidBodyExt& pmdRigidBody, MMDModel* model, MMDNode* node);
		bool Create(const PMXRigidbody& pmxRigidBody, MMDModel* model, MMDNode* node);
		void Destroy();

		btRigidBody* GetRigidBody() const;
		uint16_t GetGroup() const;
		uint16_t GetGroupMask() const;
		// この剛体が従う（動かす）ボーンのノード（無ければ nullptr）。PucuPucuDance の変更（Issue #336 スライスD）
		MMDNode* GetNode() const { return m_node; }

		void SetActivation(bool activation);
		void ResetTransform();
		void Reset(MMDPhysics* physics);
		// 速度（線形・角）と補間用の速度を 0 にする（PucuPucuDance の変更。Issue #133）。位置は変えない
		void ZeroVelocity();

		void ReflectGlobalTransform();
		void CalcLocalTransform();

		// モデルの座標 → 共有ワールドの座標の変換（PucuPucuDance の変更。P3-2a）。既定は単位行列で、従来と同じ動き。
		// 変えると、剛体をその差分だけ動かし、速度を 0 にする
		void SetWorldFrame(const glm::mat4& frame);
		const glm::mat4& WorldFrame() const { return m_frame; }

		// キネマティック補間（PucuPucuDance の変更。Issue #336）。
		// ボーン追従（PMX で Static）の剛体の姿勢を、サブステップごとに前フレームの終点→今フレームの終点で補間して
		// Bullet のモーションステートへ渡す。手動サブステップ化で体が一瞬だけ速く動いて止まる形を消す
		bool IsKinematicFollower() const { return m_rigidBodyType == RigidBodyType::Kinematic; }
		void BeginKinematicInterpolation();
		void ApplyKinematicInterpolation(float t);
		void EndKinematicInterpolation();

		// 速度の上限を超えた剛体だけを、骨の今の姿勢へ戻して速度を 0 にする（PucuPucuDance の変更。Issue #336）。
		// 戻したら true。動く剛体（演算中）だけが対象
		bool RecoverIfOverLimit(MMDPhysics* physics, float maxLinearSpeed, float maxAngularSpeed);

		// 物理の強さ（PucuPucuDance の変更。Issue #336）。
		// 剛体ごとの重力の倍率と、減衰の基準値（読み込み時の PMX の減衰を変換した値）。既定は 1.0 / PMX の値のまま
		float BaseLinearDamping() const { return m_baseLinearDamping; }
		float BaseAngularDamping() const { return m_baseAngularDamping; }
		void SetDamping(float linear, float angular);
		float GravityScale() const { return m_gravityScale; }
		void SetGravityScale(float scale);
		// 剛体の重力を指定した加速度にする（m_gravityScale は変えない）
		void ApplyGravity(float x, float y, float z);

		glm::mat4 GetTransform();

	private:
		enum class RigidBodyType
		{
			Kinematic,
			Dynamic,
			Aligned,
		};

	private:
		std::unique_ptr<btCollisionShape>	m_shape;
		std::unique_ptr<MMDMotionState>		m_activeMotionState;
		std::unique_ptr<MMDMotionState>		m_kinematicMotionState;
		std::unique_ptr<btRigidBody>		m_rigidBody;

		RigidBodyType	m_rigidBodyType;
		uint16_t		m_group;
		uint16_t		m_groupMask;

		MMDNode*	m_node;
		glm::mat4	m_offsetMat;
		glm::mat4	m_frame = glm::mat4(1);
		float		m_baseLinearDamping = 0.0f;
		float		m_baseAngularDamping = 0.0f;
		float		m_gravityScale = 1.0f;

		std::string					m_name;
	};

	class MMDJoint
	{
	public:
		MMDJoint();
		~MMDJoint();
		MMDJoint(const MMDJoint& rhs) = delete;
		MMDJoint& operator = (const MMDJoint& rhs) = delete;

		bool CreateJoint(const PMDJointExt& pmdJoint, MMDRigidBody* rigidBodyA, MMDRigidBody* rigidBodyB);
		bool CreateJoint(const PMXJoint& pmxJoint, MMDRigidBody* rigidBodyA, MMDRigidBody* rigidBodyB);
		void Destroy();

		btTypedConstraint* GetConstraint() const;

	private:
		std::unique_ptr<btTypedConstraint>	m_constraint;
	};

	class MMDPhysics
	{
	public:
		MMDPhysics();
		~MMDPhysics();

		MMDPhysics(const MMDPhysics& rhs) = delete;
		MMDPhysics& operator = (const MMDPhysics& rhs) = delete;

		bool Create();
		void Destroy();

		void SetFPS(float fps);
		float GetFPS() const;
		void SetMaxSubStepCount(int numSteps);
		int GetMaxSubStepCount() const;
		void Update(float time);

		void AddRigidBody(MMDRigidBody* mmdRB);
		void RemoveRigidBody(MMDRigidBody* mmdRB);
		void AddJoint(MMDJoint* mmdJoint);
		void RemoveJoint(MMDJoint* mmdJoint);

		btDiscreteDynamicsWorld* GetDynamicsWorld() const;

		// 持ち主が違う剛体どうしを衝突させない（PucuPucuDance の変更。P3-1a）。
		// 持ち主は btCollisionObject の userIndex（1 以上）で表す。0 以下（床・フィールドなど）は持ち主なしで、制限しない
		void SetBlockCrossOwner(bool block);
		bool BlockCrossOwner() const;

		// 速度の上限と自動復旧（PucuPucuDance の変更。Issue #336）。
		// 既定は 300 単位/秒、400 rad/秒。実測の通常のダンスの最大（約 183 単位/秒、211 rad/秒）より十分大きい値
		void SetVelocityLimits(float linearMax, float angularMax);
		float MaxLinearSpeed() const { return m_maxLinearSpeed; }
		float MaxAngularSpeed() const { return m_maxAngularSpeed; }
		uint64_t RecoveryCount() const { return m_recoveryCount; }
		void ResetRecoveryCount() { m_recoveryCount = 0; }

	private:
		std::unique_ptr<btBroadphaseInterface>				m_broadphase;
		std::unique_ptr<btDefaultCollisionConfiguration>	m_collisionConfig;
		std::unique_ptr<btCollisionDispatcher>				m_dispatcher;
		std::unique_ptr<btSequentialImpulseConstraintSolver>	m_solver;
		std::unique_ptr<btDiscreteDynamicsWorld>			m_world;
		std::unique_ptr<btCollisionShape>					m_groundShape;
		std::unique_ptr<btMotionState>						m_groundMS;
		std::unique_ptr<btRigidBody>						m_groundRB;
		std::unique_ptr<btOverlapFilterCallback>			m_filterCB;
		std::vector<MMDRigidBody*>							m_rigidBodies;	// このワールドに入っている剛体（補間と安全弁で使う）

		double	m_fps;
		int		m_maxSubStepCount;
		double	m_localTime = 0.0;		// 手動サブステップ用の余り時間（秒）
		float	m_maxLinearSpeed = 300.0f;
		float	m_maxAngularSpeed = 400.0f;
		uint64_t m_recoveryCount = 0;
	};

}
#endif // SABA_MODEL_MMDMODEL_MMDPHYSICS_H_

