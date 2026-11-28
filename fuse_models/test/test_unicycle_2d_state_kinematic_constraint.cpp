/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Clearpath Robotics
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */
#include <fuse_core/eigen.h>
#include <fuse_core/eigen_gtest.h>
#include <fuse_core/serialization.h>
#include <fuse_core/transaction.h>
#include <fuse_core/uuid.h>
#include <fuse_graphs/hash_graph.h>
#include <fuse_models/unicycle_2d_state_kinematic_constraint.h>
#include <fuse_variables/acceleration_linear_2d_stamped.h>
#include <fuse_variables/orientation_2d_stamped.h>
#include <fuse_variables/position_2d_stamped.h>
#include <fuse_variables/velocity_angular_2d_stamped.h>
#include <fuse_variables/velocity_linear_2d_stamped.h>
#include <ros/time.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <new>
#include <sstream>
#include <string>
#include <vector>

using fuse_models::Unicycle2DStateKinematicConstraint;
using fuse_variables::AccelerationLinear2DStamped;
using fuse_variables::Orientation2DStamped;
using fuse_variables::Position2DStamped;
using fuse_variables::VelocityAngular2DStamped;
using fuse_variables::VelocityLinear2DStamped;

/*
 * Whether deserializing an over-aligned type (alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__) breaks depends on the
 * address returned by operator new(std::size_t), i.e. on the allocator state. To reproduce it deterministically, this
 * test executable replaces the global allocation functions with a worst case that is still standard-conforming:
 * operator new(std::size_t) returns memory aligned to __STDCPP_DEFAULT_NEW_ALIGNMENT__ (16 bytes on x86-64), but never
 * to twice that, while operator new(std::size_t, std::align_val_t) honours the requested alignment.
 */
namespace
{

constexpr std::size_t kDefaultNewAlignment = __STDCPP_DEFAULT_NEW_ALIGNMENT__;

/**
 * @brief Allocate memory aligned to @p alignment and, if @p misalign is true, NOT aligned to 2 * @p alignment
 *
 * The pointer returned by std::malloc is stored right before the returned address, so deallocate() can free it.
 */
void* allocate(const std::size_t size, const std::size_t alignment, const bool misalign)
{
  // Room for the header, the round up to 2 * alignment, and the misalignment
  void* const raw = std::malloc(size + sizeof(void*) + 3 * alignment);
  if (!raw)
  {
    throw std::bad_alloc();
  }

  auto address = reinterpret_cast<std::uintptr_t>(raw) + sizeof(void*);
  address = (address + 2 * alignment - 1) / (2 * alignment) * (2 * alignment);
  if (misalign)
  {
    address += alignment;
  }

  void** const ptr = reinterpret_cast<void**>(address);
  ptr[-1] = raw;
  return ptr;
}

void deallocate(void* const ptr) noexcept
{
  if (ptr)
  {
    std::free(static_cast<void**>(ptr)[-1]);
  }
}

/**
 * @brief Check the alignment at runtime
 *
 * The volatile keeps the compiler from folding the check using the alignment of the pointed-to type.
 */
bool isAligned(const void* const ptr, const std::size_t alignment)
{
  const volatile std::uintptr_t address = reinterpret_cast<std::uintptr_t>(ptr);
  return address % alignment == 0;
}

template <typename T>
std::string serialize(const T& object)
{
  std::ostringstream stream;
  {
    fuse_core::BinaryOutputArchive archive(stream);
    object.serialize(archive);
  }
  return stream.str();
}

template <typename T>
void deserialize(const std::string& data, T& object)
{
  std::istringstream stream(data);
  fuse_core::BinaryInputArchive archive(stream);
  object.deserialize(archive);
}

/**
 * @brief Deserialize and exit successfully, to run in a death test
 *
 * Constructing a fuse_core::Matrix8d in misaligned memory aborts the process on an Eigen assertion, so the tests try
 * deserializing in a child process first, to fail that test only.
 */
template <typename T>
[[noreturn]] void deserializeAndExit(const std::string& data)
{
  T object;
  deserialize(data, object);
  std::exit(EXIT_SUCCESS);
}

}  // namespace

void* operator new(const std::size_t size)
{
  return allocate(size, kDefaultNewAlignment, true);
}

void* operator new(const std::size_t size, const std::align_val_t alignment)
{
  return allocate(size, std::max(static_cast<std::size_t>(alignment), kDefaultNewAlignment), false);
}

void operator delete(void* const ptr) noexcept
{
  deallocate(ptr);
}

void operator delete(void* const ptr, std::size_t /* size */) noexcept
{
  deallocate(ptr);
}

void operator delete(void* const ptr, std::align_val_t /* alignment */) noexcept
{
  deallocate(ptr);
}

void operator delete(void* const ptr, std::size_t /* size */, std::align_val_t /* alignment */) noexcept
{
  deallocate(ptr);
}

class Unicycle2DStateKinematicConstraintDeserialization : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (alignof(fuse_core::Matrix8d) <= kDefaultNewAlignment)
    {
      GTEST_SKIP() << "fuse_core::Matrix8d alignment (" << alignof(fuse_core::Matrix8d)
                   << ") is not above the default operator new alignment (" << kDefaultNewAlignment
                   << "), e.g. because AVX is disabled, so there is nothing to reproduce";
    }

    const ros::Time stamp1(1234, 5678);
    const ros::Time stamp2(1235, 5678);
    const auto device_uuid = fuse_core::uuid::generate("walle");

    const auto position1 = Position2DStamped::make_shared(stamp1, device_uuid);
    const auto yaw1 = Orientation2DStamped::make_shared(stamp1, device_uuid);
    const auto linear_velocity1 = VelocityLinear2DStamped::make_shared(stamp1, device_uuid);
    const auto yaw_velocity1 = VelocityAngular2DStamped::make_shared(stamp1, device_uuid);
    const auto linear_acceleration1 = AccelerationLinear2DStamped::make_shared(stamp1, device_uuid);

    const auto position2 = Position2DStamped::make_shared(stamp2, device_uuid);
    const auto yaw2 = Orientation2DStamped::make_shared(stamp2, device_uuid);
    const auto linear_velocity2 = VelocityLinear2DStamped::make_shared(stamp2, device_uuid);
    const auto yaw_velocity2 = VelocityAngular2DStamped::make_shared(stamp2, device_uuid);
    const auto linear_acceleration2 = AccelerationLinear2DStamped::make_shared(stamp2, device_uuid);

    fuse_core::Vector8d process_noise_diagonal;
    process_noise_diagonal << 1e-4, 1e-4, 2e-4, 1e-4, 1e-4, 2e-4, 1e-4, 1e-4;
    const fuse_core::Matrix8d covariance = process_noise_diagonal.asDiagonal();

    constraint_ = Unicycle2DStateKinematicConstraint::make_shared(
      "test",
      *position1, *yaw1, *linear_velocity1, *yaw_velocity1, *linear_acceleration1,
      *position2, *yaw2, *linear_velocity2, *yaw_velocity2, *linear_acceleration2,
      covariance);

    const std::vector<fuse_core::Variable::SharedPtr> variables =
    {
      position1, yaw1, linear_velocity1, yaw_velocity1, linear_acceleration1,
      position2, yaw2, linear_velocity2, yaw_velocity2, linear_acceleration2
    };

    transaction_.stamp(stamp2);
    for (const auto& variable : variables)
    {
      transaction_.addVariable(variable);
    }
    transaction_.addConstraint(constraint_);
  }

  void expectDeserializedConstraint(const fuse_core::Constraint& constraint) const
  {
    const auto* const actual = dynamic_cast<const Unicycle2DStateKinematicConstraint*>(&constraint);
    ASSERT_NE(nullptr, actual);

    EXPECT_TRUE(isAligned(actual->sqrtInformation().data(), alignof(fuse_core::Matrix8d)));
    EXPECT_EQ(constraint_->uuid(), actual->uuid());
    EXPECT_EQ(constraint_->variables(), actual->variables());
    EXPECT_EQ(constraint_->dt(), actual->dt());
    EXPECT_MATRIX_EQ(constraint_->sqrtInformation(), actual->sqrtInformation());
  }

  Unicycle2DStateKinematicConstraint::SharedPtr constraint_;
  fuse_core::Transaction transaction_;
};

// The allocator above must break the precondition the deserialization relies on, or the tests below prove nothing
TEST(MisaligningAllocator, OperatorNew)
{
  const std::vector<std::size_t> sizes{ 1, 16, 32, 64, 640, 4096 };
  for (const auto size : sizes)
  {
    void* const ptr = ::operator new(size);
    EXPECT_TRUE(isAligned(ptr, kDefaultNewAlignment)) << "size " << size;
    EXPECT_FALSE(isAligned(ptr, 2 * kDefaultNewAlignment)) << "size " << size;
    ::operator delete(ptr);

    for (const std::size_t alignment : { 2 * kDefaultNewAlignment, 4 * kDefaultNewAlignment })
    {
      void* const aligned_ptr = ::operator new(size, std::align_val_t{ alignment });
      EXPECT_TRUE(isAligned(aligned_ptr, alignment)) << "size " << size << ", alignment " << alignment;
      ::operator delete(aligned_ptr, std::align_val_t{ alignment });
    }
  }
}

TEST_F(Unicycle2DStateKinematicConstraintDeserialization, Transaction)
{
  const auto data = serialize(transaction_);

  ASSERT_EXIT(deserializeAndExit<fuse_core::Transaction>(data), ::testing::ExitedWithCode(EXIT_SUCCESS), "");

  fuse_core::Transaction actual;
  deserialize(data, actual);

  const auto constraints = actual.addedConstraints();
  ASSERT_EQ(1, std::distance(constraints.begin(), constraints.end()));
  expectDeserializedConstraint(*constraints.begin());
}

TEST_F(Unicycle2DStateKinematicConstraintDeserialization, Graph)
{
  fuse_graphs::HashGraph graph;
  graph.update(transaction_);
  const auto data = serialize(graph);

  ASSERT_EXIT(deserializeAndExit<fuse_graphs::HashGraph>(data), ::testing::ExitedWithCode(EXIT_SUCCESS), "");

  fuse_graphs::HashGraph actual;
  deserialize(data, actual);

  ASSERT_TRUE(actual.constraintExists(constraint_->uuid()));
  expectDeserializedConstraint(actual.getConstraint(constraint_->uuid()));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
