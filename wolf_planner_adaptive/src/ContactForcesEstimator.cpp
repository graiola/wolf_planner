/*
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */

#include "wolf_planner_adaptive/ContactForcesEstimator.h"

#include <iostream>


namespace ocs2 {
namespace legged_robot {

ContactForcesEstimator::ContactForcesEstimator()
{
  contactForces_.assign(4, vector3_t::Zero());
  contactStates_.assign(4, false);
  contactNames_.resize(4);
}

void ContactForcesEstimator::update()
{
 // TODO
}

void ContactForcesEstimator::setContactForces(const std::vector<vector3_t> &contact_forces)
{
  contactForces_ = contact_forces;
}

void ContactForcesEstimator::setContactStates(const std::vector<bool> &contact_states)
{
  contactStates_ = contact_states;
}

void ContactForcesEstimator::setContactNames(const std::vector<std::string> &contact_names)
{
  contactNames_ = contact_names;
}

const std::vector<vector3_t>& ContactForcesEstimator::getContactForces() const
{
  return contactForces_;
}

const std::vector<bool>& ContactForcesEstimator::getContactStates() const
{
  return contactStates_;
}

const std::vector<std::string>& ContactForcesEstimator::getContactNames() const
{
  return contactNames_;
}

}  // namespace legged_robot
}  // namespace ocs2
