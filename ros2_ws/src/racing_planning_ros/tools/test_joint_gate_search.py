import unittest
from joint_gate_candidate_search import choose_joint_trial, time_options


def dynamics():
    return dict(nominal_contacts_inside=True, contact_counts=[1],
                maximum_acceleration_m_s2=2., maximum_ideal_tilt_deg=10.)


class JointGateSearchTest(unittest.TestCase):
    def test_rejects_early_dynamic_only_candidate_then_selects_body_fit(self):
        trials = [dict(metrics=dynamics(), envelope=dict(status='envelope_condition_failed')),
                  dict(metrics=dynamics(), envelope=dict(status='enclosed'))]
        self.assertEqual(choose_joint_trial(trials, 3., 15.), 1)

    def test_unknown_work_resolution_and_missing_body_results_cannot_pass(self):
        for status in ('work_limit', 'resolution_limit', 'attitude_unresolved', 'no_interaction'):
            self.assertIsNone(choose_joint_trial([dict(metrics=dynamics(), envelope=dict(status=status))], 3., 15.))
        self.assertIsNone(choose_joint_trial([dict(metrics=dynamics())], 3., 15.))

    def test_body_fit_does_not_override_dynamics_or_repeated_contacts(self):
        for key, value in [('maximum_acceleration_m_s2', 4.), ('maximum_ideal_tilt_deg', 20.), ('contact_counts', [2]), ('contact_counts', [])]:
            bad = dynamics(); bad[key] = value
            self.assertIsNone(choose_joint_trial([dict(metrics=bad, envelope=dict(status='enclosed'))], 3., 15.))

    def test_bounded_time_order_prefers_unchanged_approach(self):
        stages = time_options([1., .5])
        self.assertEqual(stages[0], [[1., .5], [1., .75], [1., 1.], [1., 1.25], [1., 1.5]])
        self.assertEqual(stages[1][0], [1.1, .5])
        self.assertEqual(stages[1][-1], [1.5, 1.5])
        for group in time_options([3., 3., 3., .5]):
            for option in group:
                self.assertLessEqual(sum(option), 10.)
                self.assertLessEqual(max(option), 3.)


if __name__ == '__main__': unittest.main()
