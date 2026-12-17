#pragma once

#include <algorithm>
#include <cmath>
#include <deque>

namespace hexplore_aerial {
// A newest-only slot can starve a sensor whose scan is consistently just newer
// than the latest estimator pose: the next scan replaces it before its right
// interpolation bracket arrives. Keep a small bounded acquisition history and
// choose the newest scan whose original timestamp already has a valid pose.
template <typename T>
class PendingScans {
 public:
  void push(const T& value, double stamp) {
    if (!std::isfinite(stamp)) return;
    auto at=std::lower_bound(scans_.begin(),scans_.end(),stamp,
        [](const Entry& entry,double t){return entry.stamp<t;});
    if(at!=scans_.end()&&at->stamp==stamp)at->value=value;
    else scans_.insert(at,{stamp,value});
    while(scans_.size()>4)scans_.pop_front();
  }
  template <typename Ready>
  T takeNewestReady(double epoch,double now,double max_age,Ready ready) {
    const double oldest=std::max(epoch,now-max_age);
    while(!scans_.empty()&&scans_.front().stamp<oldest)scans_.pop_front();
    for(std::size_t i=scans_.size();i>0;--i) {
      if(!ready(scans_[i-1].value))continue;
      T value=scans_[i-1].value;
      scans_.erase(scans_.begin(),scans_.begin()+i);
      return value;
    }
    return T{};
  }
  void merge(const PendingScans& waiting) {
    for(const auto& entry:waiting.scans_)push(entry.value,entry.stamp);
  }
  void clear(){scans_.clear();}
  std::size_t size()const{return scans_.size();}
 private:
  struct Entry {double stamp;T value;};
  std::deque<Entry> scans_;
};
}  // namespace hexplore_aerial
