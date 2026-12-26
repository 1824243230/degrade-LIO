/**
 * Copyright 2024, Massachusetts Institute of Technology,
 * Cambridge, MA 02139
 * All Rights Reserved
 * Authors: Hyungtae Lim, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 */

#include "kiss_matcher/ROBINMatching.hpp"

#include <algorithm>
#include <tuple>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace kiss_matcher {

namespace {
std::vector<size_t> graphInliers(const Eigen::Matrix3Xd& source, const Eigen::Matrix3Xd& target,
                                 float noise_bound, const std::string& mode) {
  robin::InlierGraphStructure structure;
  if (mode == "max_core") structure = robin::InlierGraphStructure::MAX_CORE;
  else if (mode == "max_clique") structure = robin::InlierGraphStructure::MAX_CLIQUE;
  else throw std::invalid_argument("unsupported ROBIN mode: " + mode);
  std::unique_ptr<robin::IGraph> graph(robin::Make3dRegInvGraph(source, target, noise_bound));
  return robin::FindInlierStructure(graph.get(), structure);
}
}  // namespace

ROBINMatching::ROBINMatching(const float noise_bound,
                             const int num_max_corr,
                             const float tuple_scale) {
  noise_bound_      = noise_bound;
  num_max_corr_     = num_max_corr;
  tuple_test_ratio_ = tuple_scale;
}

// NOTE(hlim): I don't recommend you using `use_ratio_test` in most cases,
// because setting `use_ratio_test` to `true` sometimes significantly reduces the number of
// correspondences
std::vector<std::pair<int, int>> ROBINMatching::establishCorrespondences(
    const std::vector<Eigen::Vector3f>& source_points,
    const std::vector<Eigen::Vector3f>& target_points,
    const Feature& source_features,
    const Feature& target_features,
    std::string robin_mode,
    float tuple_scale,
    bool use_ratio_test) {
  return establishWithIndexes(source_points,target_points,source_features,target_features,robin_mode,
                              tuple_scale,use_ratio_test,nullptr,nullptr);
}

ROBINMatching::DescriptorIndex::DescriptorIndex(const Feature& features)
    : identity_(features.data()), rows_(features.size()) {
  if (features.empty() || !features[0].size()) throw std::invalid_argument("empty descriptor index");
  const size_t dimension = features[0].size();
  values_.reserve(rows_*dimension);
  for (const auto& feature : features) {
    if (size_t(feature.size())!=dimension || !feature.allFinite()) throw std::invalid_argument("invalid descriptor");
    values_.insert(values_.end(),feature.data(),feature.data()+dimension);
  }
  flann::Matrix<float> dataset(values_.data(),rows_,dimension);
  tree_.reset(new KDTree(dataset,flann::KDTreeSingleIndexParams(15)));
  tree_->buildIndex();
}

std::vector<std::pair<int,int>> ROBINMatching::establishWithIndexes(
    const std::vector<Eigen::Vector3f>& source_points,const std::vector<Eigen::Vector3f>& target_points,
    const Feature& source_features,const Feature& target_features,std::string robin_mode,
    float tuple_scale,bool use_ratio_test,const DescriptorIndex* source_index,const DescriptorIndex* target_index) {
  if ((source_index && !source_index->belongsTo(source_features)) ||
      (target_index && !target_index->belongsTo(target_features)))
    throw std::invalid_argument("descriptor index belongs to another feature set");
  pointcloud_.clear();
  features_.clear();

  corres_cross_checked_.clear();
  corres_.clear();
  num_init_corr_ = num_pruned_corr_ = 0;
  rejection_time_ = 0.;

  if (source_points.size() != source_features.size() || target_points.size() != target_features.size())
    throw std::invalid_argument("one descriptor is required per keypoint");
  // Feature extraction may reject every point in a sparse/featureless tile.
  // FLANN's index builder accesses data[0], so no index can be built here.
  if (source_points.empty() || target_points.empty() ||
      source_features.empty() || target_features.empty()) return corres_;
  if (source_features.front().size() != target_features.front().size())
    throw std::invalid_argument("source and target descriptor dimensions differ");

  pointcloud_.emplace_back(source_points);
  pointcloud_.emplace_back(target_points);

  features_.emplace_back(source_features);
  features_.emplace_back(target_features);

  setStatuses();
  match(robin_mode, tuple_scale, use_ratio_test, source_index, target_index);

  return corres_;
}

void ROBINMatching::match(const std::string& robin_mode,float tuple_scale,bool use_ratio_test,
                          const DescriptorIndex* source,const DescriptorIndex* target) {
  const int num_candidates = use_ratio_test ? 2 : 1;
  if (nPti_ < num_candidates) return;
  std::unique_ptr<DescriptorIndex> temporary_i, temporary_j;
  const auto* index_i = swapped_ ? target : source;
  const auto* index_j = swapped_ ? source : target;
  if (!index_i) temporary_i = std::make_unique<DescriptorIndex>(features_[fi_]);
  if (!index_j) temporary_j = std::make_unique<DescriptorIndex>(features_[fj_]);
  const auto& feature_tree_i = index_i ? index_i->tree() : temporary_i->tree();
  const auto& feature_tree_j = index_j ? index_j->tree() : temporary_j->tree();

  std::vector<std::array<int, 2>> corres_K(nPtj_, {0, 0});
  std::vector<std::array<int, 2>> corres_K2(nPti_, {0, 0});
  std::vector<std::array<float, 2>> dis_j(nPtj_, {0.0, 0.0});
  std::vector<std::array<float, 2>> dis_i(nPti_, {0.0, 0.0});

  std::vector<std::pair<int, int>> corres_ij;
  std::vector<std::pair<int, int>> corres_ji;

  std::vector<int> i_to_j_multi_flann(nPti_, -1);
  std::vector<int> j_to_i_multi_flann(nPtj_, -1);

  corres_cross_checked_.clear();

  std::vector<std::tuple<int, int, float>> matched_pairs;  // (ji, j, ratio)

  tbb::parallel_for(tbb::blocked_range<size_t>(0, nPtj_), [&](tbb::blocked_range<size_t> r) {
    for (size_t j = r.begin(); j < r.end(); ++j) {
      const int found = searchKDTree(feature_tree_i, features_[fj_][j], corres_K[j], dis_j[j], num_candidates);
      // A ratio requires two neighbours and a positive denominator. Two
      // identical descriptors otherwise produce 0/0 and a spurious match.
      if (found != num_candidates) continue;
      bool is_over_ratio = use_ratio_test && (dis_j[j][1] <= 0.f || dis_j[j][0] > thr_ratio_test_ * dis_j[j][1]);
      if (dis_j[j][0] > sqr_thr_dist_ || is_over_ratio) {
        continue;
      }
      if (corres_K[j][0] >= 0 && corres_K[j][0] < nPti_) {
        j_to_i_multi_flann[j] = corres_K[j][0];
      }
    }
  });

  // Only proposed source indices need a reciprocal lookup. Deduplicate before
  // parallel work so every cache entry still has exactly one writer.
  std::vector<size_t> proposed;
  std::vector<uint8_t> seen(nPti_,0);
  for(int index:j_to_i_multi_flann)
    if(index>=0 && !seen[index]) {seen[index]=1;proposed.push_back(index);}
  const int reverse_neighbors = use_ratio_test && nPtj_ > 1 ? 2 : 1;
  tbb::parallel_for(tbb::blocked_range<size_t>(0,proposed.size()),[&](const auto& range) {
    for(size_t k=range.begin();k<range.end();++k) {
      const auto i=proposed[k];
      const int found = searchKDTree(feature_tree_j, features_[fi_][i], corres_K2[i],
                                     dis_i[i], reverse_neighbors);
      if (found != reverse_neighbors) continue;
      // An exact tie also makes the reciprocal neighbour ambiguous when the
      // repeated descriptor is on the smaller side of the two feature sets.
      if (reverse_neighbors == 2 && dis_i[i][0] == dis_i[i][1]) continue;
      i_to_j_multi_flann[i] = corres_K2[i][0];
    }
  });

  // Note(hlim): ratio-based filtering was better than distance-based filtering!
  // Success rate in the KITTI 10m benchmark:
  // float ratio = dis_j[j][0] / dis_j[j][1]; <- 98.56%
  // float ratio = dis_j[j][0];               <- 97.84%
  matched_pairs.reserve(nPti_);
  for (ssize_t j = 0; j < nPtj_; j++) {
    int ji = j_to_i_multi_flann[j];
    if (ji != -1 && j == i_to_j_multi_flann[ji]) {
      float ratio = use_ratio_test ? dis_j[j][0] / dis_j[j][1] : 0.0;
      matched_pairs.emplace_back(ji, j, ratio);
    }
  }

  if (matched_pairs.size() > num_max_corr_) {
    if (use_ratio_test) {
      std::sort(matched_pairs.begin(), matched_pairs.end(), [](const auto& a, const auto& b) {
        return std::get<2>(a) < std::get<2>(b);
      });
      matched_pairs.resize(num_max_corr_);
    } else {
      // Fisher-Yates-like partial shuffle
      // NOTE(hlim) Due to the randomness, sometimes it fails
      std::random_device rd;
      std::mt19937 gen(rd());

      for (size_t i = 0; i < num_max_corr_; ++i) {
        size_t j = i + gen() % (matched_pairs.size() - i);
        std::swap(matched_pairs[i], matched_pairs[j]);
      }
      matched_pairs.resize(num_max_corr_);
    }
  }

  for (const auto& corres : matched_pairs) {
    corres_cross_checked_.emplace_back(
        std::pair<int, int>(std::get<0>(corres), std::get<1>(corres)));
  }

  // Compatibility test for outlier pruning
  corres_.clear();
  auto t_rejection_init = std::chrono::high_resolution_clock::now();
  if (robin_mode == "None") {
    runTupleTest(corres_cross_checked_, corres_, tuple_scale);
  } else if (robin_mode == "max_core" || robin_mode == "max_clique") {
    applyOutlierPruning(corres_cross_checked_, corres_, robin_mode);
  } else {
    throw std::invalid_argument("unsupported ROBIN mode: " + robin_mode);
  }
  auto t_rejection_end = std::chrono::high_resolution_clock::now();
  rejection_time_ =
      std::chrono::duration_cast<std::chrono::duration<double>>(t_rejection_end - t_rejection_init)
          .count();
}

void ROBINMatching::setStatuses() {
  fi_ = 0;  // source idx
  fj_ = 1;  // destination idx

  swapped_ = false;

  if (pointcloud_[fj_].size() > pointcloud_[fi_].size()) {
    size_t temp = fi_;
    fi_         = fj_;
    fj_         = temp;
    swapped_    = true;
  }

  nPti_ = pointcloud_[fi_].size();
  nPtj_ = pointcloud_[fj_].size();
}

void ROBINMatching::runTupleTest(const std::vector<std::pair<int, int>>& corres,
                                 std::vector<std::pair<int, int>>& corres_out,
                                 const float /*tuple_scale*/) {
  if (!corres.empty()) {
    size_t rand0, rand1, rand2;
    size_t idi0, idi1, idi2;
    size_t idj0, idj1, idj2;
    size_t ncorr           = corres.size();
    size_t number_of_trial = ncorr * 100;
    std::vector<std::pair<int, int>> corres_tuple;
    corres_tuple.reserve(ncorr);

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<size_t> distribution(0, ncorr - 1);

    std::vector<bool> is_already_included(ncorr, false);

    corres_out.clear();

    for (size_t i = 0; i < number_of_trial; i++) {
      rand0 = distribution(gen);
      rand1 = distribution(gen);
      rand2 = distribution(gen);

      idi0 = corres[rand0].first;
      idj0 = corres[rand0].second;
      idi1 = corres[rand1].first;
      idj1 = corres[rand1].second;
      idi2 = corres[rand2].first;
      idj2 = corres[rand2].second;

      if (!isValidIndex(idi0, nPti_)) {
        continue;
      }
      if (!isValidIndex(idi1, nPti_)) {
        continue;
      }
      if (!isValidIndex(idi2, nPti_)) {
        continue;
      }
      if (!isValidIndex(idj0, nPtj_)) {
        continue;
      }
      if (!isValidIndex(idj1, nPtj_)) {
        continue;
      }
      if (!isValidIndex(idj2, nPtj_)) {
        continue;
      }

      // collect 3 points from i-th fragment
      const Eigen::Vector3f& pti0 = pointcloud_[fi_][idi0];
      const Eigen::Vector3f& pti1 = pointcloud_[fi_][idi1];
      const Eigen::Vector3f& pti2 = pointcloud_[fi_][idi2];

      float li0 = (pti0 - pti1).norm();
      float li1 = (pti1 - pti2).norm();
      float li2 = (pti2 - pti0).norm();

      // collect 3 points from j-th fragment
      const Eigen::Vector3f& ptj0 = pointcloud_[fj_][idj0];
      const Eigen::Vector3f& ptj1 = pointcloud_[fj_][idj1];
      const Eigen::Vector3f& ptj2 = pointcloud_[fj_][idj2];

      float lj0 = (ptj0 - ptj1).norm();
      float lj1 = (ptj1 - ptj2).norm();
      float lj2 = (ptj2 - ptj0).norm();

      static float thr = noise_bound_;
      if (li0 - thr > lj0 || lj0 > li0 + thr) {
        continue;
      }
      if (li1 - thr > lj1 || lj1 > li1 + thr) {
        continue;
      }
      if (li2 - thr > lj2 || lj2 > li2 + thr) {
        continue;
      }

      if (!is_already_included[rand0]) {
        corres_tuple.emplace_back(idi0, idj0);
        is_already_included[rand0] = true;
      }
      if (!is_already_included[rand1]) {
        corres_tuple.emplace_back(idi1, idj1);
        is_already_included[rand1] = true;
      }
      if (!is_already_included[rand2]) {
        corres_tuple.emplace_back(idi2, idj2);
        is_already_included[rand2] = true;
      }
      //      }
    }
    corres_out.clear();

    for (size_t i = 0; i < corres_tuple.size(); ++i) {
      if (swapped_) {
        corres_out.emplace_back(std::pair<int, int>(corres_tuple[i].second, corres_tuple[i].first));
      } else {
        corres_out.emplace_back(std::pair<int, int>(corres_tuple[i].first, corres_tuple[i].second));
      }
    }
  } else {
    std::invalid_argument("Wrong tuple constraint has come.");
  }
}

void ROBINMatching::applyOutlierPruning(const std::vector<std::pair<int, int>>& corres,
                                        std::vector<std::pair<int, int>>& corres_out,
                                        const std::string& robin_mode) {
  if (!corres.empty()) {
    size_t ncorr = corres.size();
    std::vector<bool> is_already_included(ncorr, false);
    corres_out.clear();

    Eigen::Matrix<double, 3, Eigen::Dynamic> src_robin(3, ncorr);
    Eigen::Matrix<double, 3, Eigen::Dynamic> tgt_robin(3, ncorr);

#pragma omp parallel for
    for (size_t i = 0; i < ncorr; ++i) {
      src_robin.col(i) = pointcloud_[fi_][corres[i].first].cast<double>();
      tgt_robin.col(i) = pointcloud_[fj_][corres[i].second].cast<double>();
    }

    const auto filtered_indices = graphInliers(src_robin, tgt_robin, noise_bound_, robin_mode);

    for (size_t i = 0; i < filtered_indices.size(); ++i) {
      const auto& corres_pair = corres[filtered_indices[i]];
      if (swapped_) {
        corres_out.emplace_back(corres_pair.second, corres_pair.first);
      } else {
        corres_out.emplace_back(corres_pair.first, corres_pair.second);
      }
    }

    num_init_corr_   = ncorr;
    num_pruned_corr_ = filtered_indices.size();
  }
}

std::vector<size_t> ROBINMatching::applyOutlierPruning(
    const std::vector<Eigen::Vector3f>& src_matched,
    const std::vector<Eigen::Vector3f>& tgt_matched,
    const std::string& robin_mode) {
  if (src_matched.size() != tgt_matched.size())
    throw std::invalid_argument("matched source and target sizes differ");
  num_init_corr_ = src_matched.size();
  num_pruned_corr_ = 0;
  if (src_matched.size() < 2) return {};

  Eigen::Matrix<double, 3, Eigen::Dynamic> src_robin(3, src_matched.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> tgt_robin(3, tgt_matched.size());

#pragma omp parallel for
  for (size_t i = 0; i < num_init_corr_; ++i) {
    src_robin.col(i) = src_matched[i].cast<double>();
    tgt_robin.col(i) = tgt_matched[i].cast<double>();
  }

  const auto filtered_indices = graphInliers(src_robin, tgt_robin, noise_bound_, robin_mode);

  num_pruned_corr_ = filtered_indices.size();
  return filtered_indices;
}

template <typename T>
int ROBINMatching::searchKDTree(const KDTree& tree,
                                 const T& input,
                                 std::array<int, 2>& indices,
                                 std::array<float, 2>& dists,
                                 int nn) {
  size_t rows_t = 1;
  size_t dim    = input.size();

  std::vector<float> query;
  query.resize(rows_t * dim);
  for (size_t i = 0; i < dim; ++i) query[i] = input(i);
  flann::Matrix<float> query_mat(&query[0], rows_t, dim);

  flann::Matrix<int> indices_mat(&indices[0], rows_t, nn);
  flann::Matrix<float> dists_mat(&dists[0], rows_t, nn);

  auto flann_params = flann::SearchParams(128);
  flann_params.cores       = 1;
  return tree.knnSearch(query_mat, indices_mat, dists_mat, nn, flann_params);
}

template <typename T>
void ROBINMatching::searchKDTreeAll(KDTree* tree,
                                    const std::vector<T>& inputs,
                                    std::vector<int>& indices,
                                    std::vector<float>& dists,
                                    int nn) {
  size_t dim = inputs[0].size();

  std::vector<float> query(inputs.size() * dim);
  for (size_t i = 0; i < inputs.size(); ++i) {
    for (int j = 0; j < dim; ++j) {
      query[i * dim + j] = inputs[i](j);
    }
  }
  flann::Matrix<float> query_mat(&query[0], inputs.size(), dim);

  indices.resize(inputs.size() * nn);
  dists.resize(inputs.size() * nn);
  flann::Matrix<int> indices_mat(&indices[0], inputs.size(), nn);
  flann::Matrix<float> dists_mat(&dists[0], inputs.size(), nn);

  auto flann_params  = flann::SearchParams(128);
  flann_params.cores = 8;
  tree->knnSearch(query_mat, indices_mat, dists_mat, nn, flann_params);
}

}  // namespace kiss_matcher
